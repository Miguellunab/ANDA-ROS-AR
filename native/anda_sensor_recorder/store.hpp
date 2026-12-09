#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <sqlite3.h>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <vector>

namespace anda {

// Stream IDs and on-disk layout are part of the dataset format.
enum Stream { RGB = 1, Stereo, Imu, Vio, Current, Predicted, VSync, DeviceState, End };
constexpr const char* streamNames[] = {
    "", "rgb", "stereo", "imu", "pose_vio", "pose_current", "pose_predicted", "vsync", "device_state"
};

struct Event {
    Stream stream;
    uint64_t sequence = 0;
    uint64_t hostNs;
    std::optional<double> sdkTime;
    std::optional<uint64_t> sdkNs, sdkSequence, queryEndNs;
    std::optional<int> width, height, mask, result, status, stateId, stateValue;
    std::vector<uint8_t> data;

    Event(Stream stream, uint64_t hostNs) : stream(stream), hostNs(hostNs) {}
};

struct Bytes {
    const void* data = nullptr;
    size_t size = 0;
};

struct Counters {
    std::atomic<uint64_t> received{0}, invalid{0}, queueDropped{0}, written{0};
};

inline bool isImage(Stream stream) { return stream == RGB || stream == Stereo; }

class Store {
public:
    explicit Store(const std::filesystem::path& path, bool preview, size_t imageLimit = 32 << 20,
                   bool live = false)
        : preview_(preview), live_(live), imageLimit_(imageLimit) {
        if (sqlite3_open_v2(path.c_str(), &db_, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE, nullptr) != SQLITE_OK) {
            std::string error = sqlite3_errmsg(db_);
            sqlite3_close(db_);
            throw std::runtime_error(error);
        }
        try {
            sql(live_ ? "PRAGMA journal_mode = WAL" : "PRAGMA journal_mode = DELETE");
            if (live_) sql("PRAGMA wal_autocheckpoint = 8192");
            sql(R"sql(
                PRAGMA synchronous = FULL;
                PRAGMA temp_store = MEMORY;
                PRAGMA cache_size = -8192;
                PRAGMA user_version = 1;
                CREATE TABLE metadata(key TEXT PRIMARY KEY, value TEXT NOT NULL);
                CREATE TABLE events(
                    stream INTEGER NOT NULL, sequence INTEGER NOT NULL, host_ns INTEGER NOT NULL,
                    sdk_time REAL, sdk_ns INTEGER, sdk_sequence INTEGER, query_end_ns INTEGER,
                    width INTEGER, height INTEGER, mask INTEGER, result INTEGER, status INTEGER,
                    state_id INTEGER, state_value INTEGER, payload BLOB,
                    PRIMARY KEY(stream, sequence)
                );
                CREATE INDEX events_timeline ON events(host_ns, stream, sequence);
                CREATE TABLE counts(
                    stream INTEGER PRIMARY KEY, received INTEGER NOT NULL, written INTEGER NOT NULL,
                    invalid INTEGER NOT NULL, queue_dropped INTEGER NOT NULL
                );
            )sql");
            put("format", "anda-multisensor");
            put("state", "open");
        } catch (...) {
            sqlite3_close(db_);
            throw;
        }
    }

    Store(const Store&) = delete;
    Store& operator=(const Store&) = delete;

    ~Store() {
        drain();
        sqlite3_close(db_);
    }

    // Metadata calls belong to the main thread, before or after the async writer.
    void put(const char* key, const std::string& value) {
        Statement s(db_, "INSERT OR REPLACE INTO metadata VALUES (?, ?)");
        check(sqlite3_bind_text(s.ptr, 1, key, -1, SQLITE_STATIC));
        check(sqlite3_bind_text(s.ptr, 2, value.c_str(), -1, SQLITE_TRANSIENT));
        check(sqlite3_step(s.ptr), SQLITE_DONE);
    }

    void arm(uint64_t startNs) {
        startNs_ = startNs;
        writer_ = std::thread([this] { writeLoop(); });
        accepting_ = true;
    }

    void disarm() { accepting_ = false; }
    bool accepting() const { return accepting_.load(std::memory_order_acquire); }
    bool failed() const { return failed_; }

    // The extent is reserved before copying. In-flight copies and writes count toward
    // the cap. Two independent camera limits keep RGB from starving stereo and vice versa.
    void capture(Event event, bool valid, std::array<Bytes, 4> planes = {}) noexcept {
        if (!accepting() || event.hostNs < startNs_) return;
        auto& count = counters_[event.stream];
        event.sequence = ++count.received;
        if (!valid) {
            ++count.invalid;
            return;
        }

        size_t size = 0;
        for (const auto& plane : planes) size += plane.size;
        const int bucket = isImage(event.stream) ? event.stream : 0;
        {
            std::lock_guard lock(mutex_);
            const size_t byteLimit = bucket ? imageLimit_ : 1 << 20;
            const size_t recordLimit = bucket ? 64 : 8192;
            if (failed_ || queuedBytes_[bucket] + size > byteLimit || queuedRecords_[bucket] >= recordLimit) {
                ++count.queueDropped;
                return;
            }
            queuedBytes_[bucket] += size;
            ++queuedRecords_[bucket];
        }

        try {
            auto sample = std::make_shared<Event>(std::move(event));
            sample->data.resize(size);
            size_t offset = 0;
            for (const auto& plane : planes) {
                if (plane.size) std::memcpy(sample->data.data() + offset, plane.data, plane.size);
                offset += plane.size;
            }
            {
                std::lock_guard lock(mutex_);
                queue_.push_back(sample);
                if (preview_ && bucket) latest_[bucket] = std::move(sample);
            }
            cv_.notify_one();
        } catch (...) {
            std::lock_guard lock(mutex_);
            release(bucket, size);
            ++count.queueDropped;
        }
    }

    std::shared_ptr<const Event> latest(Stream stream) {
        std::lock_guard lock(mutex_);
        return latest_[stream];
    }

    // Called only after every producer has stopped and joined.
    void drain() {
        disarm();
        {
            std::lock_guard lock(mutex_);
            done_ = true;
        }
        cv_.notify_one();
        if (writer_.joinable()) writer_.join();
    }

    bool finish(const char* state) {
        drain();
        if (failed()) return false;
        sql("BEGIN");
        Statement s(db_, "INSERT INTO counts VALUES (?, ?, ?, ?, ?)");
        for (int i = RGB; i < End; ++i) {
            const auto& c = counters_[i];
            bind(s.ptr, 1, i);
            bind(s.ptr, 2, c.received.load());
            bind(s.ptr, 3, c.written.load());
            bind(s.ptr, 4, c.invalid.load());
            bind(s.ptr, 5, c.queueDropped.load());
            check(sqlite3_step(s.ptr), SQLITE_DONE);
            check(sqlite3_reset(s.ptr));
        }
        put("state", state);
        sql("COMMIT");
        return true;
    }

private:
    struct Statement {
        sqlite3_stmt* ptr = nullptr;
        Statement(sqlite3* db, const char* sql) {
            if (sqlite3_prepare_v2(db, sql, -1, &ptr, nullptr) != SQLITE_OK)
                throw std::runtime_error(sqlite3_errmsg(db));
        }
        ~Statement() { sqlite3_finalize(ptr); }
    };

    void check(int actual, int expected = SQLITE_OK) {
        if (actual != expected) throw std::runtime_error(sqlite3_errmsg(db_));
    }

    void sql(const char* query) { check(sqlite3_exec(db_, query, nullptr, nullptr, nullptr)); }

    void bind(sqlite3_stmt* s, int col, sqlite3_int64 v) { check(sqlite3_bind_int64(s, col, v)); }

    template<class T>
    void bind(sqlite3_stmt* s, int col, const std::optional<T>& v) {
        if (!v) check(sqlite3_bind_null(s, col));
        else if constexpr (std::is_same_v<T, double>) check(sqlite3_bind_double(s, col, *v));
        else bind(s, col, static_cast<sqlite3_int64>(*v));
    }

    void write(sqlite3_stmt* s, const Event& e) {
        bind(s, 1, e.stream);
        bind(s, 2, e.sequence);
        bind(s, 3, e.hostNs);
        bind(s, 4, e.sdkTime);
        bind(s, 5, e.sdkNs);
        bind(s, 6, e.sdkSequence);
        bind(s, 7, e.queryEndNs);
        bind(s, 8, e.width);
        bind(s, 9, e.height);
        bind(s, 10, e.mask);
        bind(s, 11, e.result);
        bind(s, 12, e.status);
        bind(s, 13, e.stateId);
        bind(s, 14, e.stateValue);
        check(sqlite3_bind_blob(s, 15, e.data.data(), static_cast<int>(e.data.size()), SQLITE_STATIC));
        check(sqlite3_step(s), SQLITE_DONE);
        check(sqlite3_reset(s));
        check(sqlite3_clear_bindings(s));
    }

    void release(int bucket, size_t size) {
        queuedBytes_[bucket] -= size;
        --queuedRecords_[bucket];
    }

    void writeLoop() noexcept {
        try {
            using namespace std::chrono;
            Statement s(db_, "INSERT INTO events VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)");
            bool pending = false;
            auto deadline = steady_clock::now();
            while (true) {
                std::shared_ptr<Event> event;
                {
                    std::unique_lock lock(mutex_);
                    const auto ready = [this] { return done_ || !queue_.empty(); };
                    if (pending) cv_.wait_until(lock, deadline, ready);
                    else cv_.wait(lock, ready);
                    if (!queue_.empty()) {
                        event = std::move(queue_.front());
                        queue_.pop_front();
                    } else if (done_) {
                        break;
                    }
                }
                if (event) {
                    if (!pending) {
                        sql("BEGIN");
                        deadline = steady_clock::now() + (live_ ? milliseconds(40) : milliseconds(1000));
                        pending = true;
                    }
                    write(s.ptr, *event);
                    ++counters_[event->stream].written;
                    std::lock_guard lock(mutex_);
                    release(isImage(event->stream) ? event->stream : 0, event->data.size());
                }
                if (pending && steady_clock::now() >= deadline) {
                    sql("COMMIT");
                    pending = false;
                }
            }
            if (pending) sql("COMMIT");
        } catch (const std::exception& error) {
            std::fprintf(stderr, "Error de escritura SQLite: %s\n", error.what());
            failed_ = true;
            disarm();
            sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
        }
    }

    sqlite3* db_ = nullptr;
    const bool preview_;
    const bool live_;
    const size_t imageLimit_;
    uint64_t startNs_ = 0;
    std::atomic<bool> accepting_{false}, failed_{false};
    std::array<Counters, End> counters_;
    std::mutex mutex_;
    std::condition_variable cv_;
    bool done_ = false;
    std::deque<std::shared_ptr<Event>> queue_;
    std::array<std::shared_ptr<const Event>, 3> latest_;
    std::array<size_t, 3> queuedBytes_{}, queuedRecords_{};
    std::thread writer_;
};

} // namespace anda
