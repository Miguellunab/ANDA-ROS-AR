#pragma once

#include <algorithm>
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

enum class LiveWalMode {
    FullAuto,
    NormalAuto,
    NormalAsyncCheckpoint,
};

inline const char* liveWalModeName(LiveWalMode mode) {
    switch (mode) {
    case LiveWalMode::FullAuto:
        return "full_auto";
    case LiveWalMode::NormalAuto:
        return "normal_auto";
    case LiveWalMode::NormalAsyncCheckpoint:
        return "normal_async";
    }
    return "unknown";
}

struct LiveConfig {
    LiveWalMode mode = LiveWalMode::NormalAsyncCheckpoint;
    int autocheckpointPages = 8192;
    int busyTimeoutMs = 500;
    int ckptBusyTimeoutMs = 200;
    int finishBusyTimeoutMs = 5000;
    int checkpointIntervalMs = 2000;
    uint64_t checkpointTriggerBytes = 64ULL << 20;
    uint64_t walSoftLimitBytes = 256ULL << 20;
    uint64_t walHardLimitBytes = 512ULL << 20;
    uint64_t minFreeBytes = 5ULL << 30;
    int starvationThreshold = 5;
    uint64_t starvationMaxWalBytes = 256ULL << 20;
    int maxBusyRetries = 5;
    uint64_t maxPageCount = 0; // 0 = unlimited; >0 allows safe SQLITE_FULL simulation in tests.
    bool switchToDeleteOnCleanFinish = true;
};

struct StoreStats {
    std::string walModeName;
    std::string stopReason;
    std::string finalJournalMode;
    uint64_t walPeakBytes = 0;
    uint64_t walFinalBytes = 0;
    uint64_t freeBytesLast = 0;
    uint64_t checkpointsAttempted = 0;
    uint64_t checkpointsOk = 0;
    uint64_t checkpointsBusy = 0;
    uint64_t starvationEvents = 0;
    uint64_t busyRetries = 0;
    int lastSqliteError = SQLITE_OK;
    int finalCheckpointRc = SQLITE_OK;
    int finalLogFrames = 0;
    int finalCkptFrames = 0;
    uint64_t commitCount = 0;
    uint64_t commitMaxUs = 0;
    double finalCheckpointMs = 0.0;
    double closeMs = 0.0;
    std::vector<uint32_t> commitDurationsUs;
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
                   bool live = false, LiveConfig liveConfig = {})
        : preview_(preview), live_(live), liveConfig_(liveConfig), imageLimit_(imageLimit),
          dbPath_(path), walPath_(path.string() + "-wal") {
        if (sqlite3_open_v2(path.c_str(), &db_, SQLITE_OPEN_READWRITE | SQLITE_OPEN_CREATE, nullptr) != SQLITE_OK) {
            std::string error = db_ ? sqlite3_errmsg(db_) : "sqlite3_open_v2 failed";
            if (db_) {
                sqlite3_close(db_);
                db_ = nullptr;
            }
            throw std::runtime_error(error);
        }
        try {
            if (live_) {
                sqlite3_busy_timeout(db_, liveConfig_.busyTimeoutMs);
                sql("PRAGMA journal_mode = WAL");
                switch (liveConfig_.mode) {
                case LiveWalMode::FullAuto:
                    sql("PRAGMA synchronous = FULL");
                    execFormatted("PRAGMA wal_autocheckpoint = %d", liveConfig_.autocheckpointPages);
                    break;
                case LiveWalMode::NormalAuto:
                    sql("PRAGMA synchronous = NORMAL");
                    execFormatted("PRAGMA wal_autocheckpoint = %d", liveConfig_.autocheckpointPages);
                    break;
                case LiveWalMode::NormalAsyncCheckpoint:
                    sql("PRAGMA synchronous = NORMAL");
                    sql("PRAGMA wal_autocheckpoint = 0");
                    break;
                }
                if (liveConfig_.maxPageCount > 0) {
                    execFormatted("PRAGMA max_page_count = %llu",
                                  static_cast<unsigned long long>(liveConfig_.maxPageCount));
                }
                finalJournalMode_ = "wal";
            } else {
                // Dataset recording mode (live_ = false) remains untouched.
                sql("PRAGMA journal_mode = DELETE");
                sql("PRAGMA synchronous = FULL");
                finalJournalMode_ = "delete";
            }
            sql(R"sql(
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
            db_ = nullptr;
            throw;
        }
    }

    Store(const Store&) = delete;
    Store& operator=(const Store&) = delete;

    ~Store() { close(); }

    // Metadata calls belong to the main thread, before or after the async writer.
    void put(const char* key, const std::string& value) {
        if (!db_) return;
        Statement s(db_, "INSERT OR REPLACE INTO metadata VALUES (?, ?)");
        check(sqlite3_bind_text(s.ptr, 1, key, -1, SQLITE_STATIC));
        check(sqlite3_bind_text(s.ptr, 2, value.c_str(), -1, SQLITE_TRANSIENT));
        stepWithRetry(s.ptr, SQLITE_DONE, live_ ? liveConfig_.maxBusyRetries : 0);
    }

    void arm(uint64_t startNs) {
        startNs_ = startNs;
        {
            std::lock_guard lock(mutex_);
            done_ = false;
        }
        if (live_ && liveConfig_.mode == LiveWalMode::NormalAsyncCheckpoint) {
            {
                std::lock_guard lock(ckptMutex_);
                ckptStop_ = false;
            }
            checkpointer_ = std::thread([this] { checkpointLoop(); });
        }
        writer_ = std::thread([this] { writeLoop(); });
        accepting_.store(true, std::memory_order_release);
    }

    void disarm() { accepting_.store(false, std::memory_order_release); }
    bool accepting() const { return accepting_.load(std::memory_order_acquire); }
    bool failed() const { return failed_.load(std::memory_order_acquire); }

    std::string stopReason() const {
        std::lock_guard lock(statsMutex_);
        return stopReason_;
    }

    StoreStats stats() const {
        StoreStats out;
        {
            std::lock_guard lock(statsMutex_);
            out.stopReason = stopReason_;
            out.finalJournalMode = finalJournalMode_;
            out.commitDurationsUs = commitDurationsUs_;
        }
        out.walModeName = live_ ? liveWalModeName(liveConfig_.mode) : "delete";
        out.walPeakBytes = walPeakBytes_.load(std::memory_order_relaxed);
        out.walFinalBytes = walFinalBytes_.load(std::memory_order_relaxed);
        out.freeBytesLast = freeBytesLast_.load(std::memory_order_relaxed);
        out.checkpointsAttempted = checkpointsAttempted_.load(std::memory_order_relaxed);
        out.checkpointsOk = checkpointsOk_.load(std::memory_order_relaxed);
        out.checkpointsBusy = checkpointsBusy_.load(std::memory_order_relaxed);
        out.starvationEvents = starvationEvents_.load(std::memory_order_relaxed);
        out.busyRetries = busyRetries_.load(std::memory_order_relaxed);
        out.lastSqliteError = lastSqliteError_.load(std::memory_order_relaxed);
        out.finalCheckpointRc = finalCheckpointRc_.load(std::memory_order_relaxed);
        out.finalLogFrames = finalLogFrames_.load(std::memory_order_relaxed);
        out.finalCkptFrames = finalCkptFrames_.load(std::memory_order_relaxed);
        out.commitCount = commitCount_.load(std::memory_order_relaxed);
        out.commitMaxUs = commitMaxUs_.load(std::memory_order_relaxed);
        out.finalCheckpointMs = finalCheckpointMs_.load(std::memory_order_relaxed);
        out.closeMs = closeMs_.load(std::memory_order_relaxed);
        return out;
    }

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
            if (failed() || queuedBytes_[bucket] + size > byteLimit || queuedRecords_[bucket] >= recordLimit) {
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
        cv_.notify_all();
        if (writer_.joinable()) writer_.join();
        stopCheckpointer();
    }

    bool finish(const char* state) {
        const auto closeStart = std::chrono::steady_clock::now();
        closeStarted_ = true;
        closeStartNs_ = closeStart;
        drain();
        if (!db_) return false;
        if (failed()) {
            if (live_ && stopReason() != "sqlite_full") {
                int logFrames = 0, ckptFrames = 0;
                const int rc = sqlite3_wal_checkpoint_v2(
                    db_, nullptr, SQLITE_CHECKPOINT_PASSIVE, &logFrames, &ckptFrames);
                finalCheckpointRc_.store(rc, std::memory_order_relaxed);
                finalLogFrames_.store(logFrames, std::memory_order_relaxed);
                finalCkptFrames_.store(ckptFrames, std::memory_order_relaxed);
            }
            walFinalBytes_.store(currentWalSizeBytes(), std::memory_order_relaxed);
            closeMs_.store(
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - closeStart).count(),
                std::memory_order_relaxed);
            return false;
        }

        if (live_) {
            sqlite3_busy_timeout(db_, liveConfig_.finishBusyTimeoutMs);
            int logFrames = 0, ckptFrames = 0;
            (void)sqlite3_wal_checkpoint_v2(db_, nullptr, SQLITE_CHECKPOINT_PASSIVE, &logFrames, &ckptFrames);
            updateWalPeak(currentWalSizeBytes());
        }

        try {
            execWithRetry(db_, "BEGIN", live_ ? liveConfig_.maxBusyRetries : 0);
            Statement s(db_, "INSERT INTO counts VALUES (?, ?, ?, ?, ?)");
            for (int i = RGB; i < End; ++i) {
                const auto& c = counters_[i];
                bind(s.ptr, 1, i);
                bind(s.ptr, 2, c.received.load());
                bind(s.ptr, 3, c.written.load());
                bind(s.ptr, 4, c.invalid.load());
                bind(s.ptr, 5, c.queueDropped.load());
                stepWithRetry(s.ptr, SQLITE_DONE, live_ ? liveConfig_.maxBusyRetries : 0);
                check(sqlite3_reset(s.ptr));
            }
            put("state", state);
            if (live_) {
                put("wal_mode", liveWalModeName(liveConfig_.mode));
                put("wal_peak_bytes", std::to_string(walPeakBytes_.load(std::memory_order_relaxed)));
                put("wal_checkpoints_attempted", std::to_string(checkpointsAttempted_.load(std::memory_order_relaxed)));
                put("wal_checkpoints_ok", std::to_string(checkpointsOk_.load(std::memory_order_relaxed)));
                put("wal_checkpoints_busy", std::to_string(checkpointsBusy_.load(std::memory_order_relaxed)));
                put("wal_starvation_events", std::to_string(starvationEvents_.load(std::memory_order_relaxed)));
                put("sqlite_busy_retries", std::to_string(busyRetries_.load(std::memory_order_relaxed)));
                put("commit_count", std::to_string(commitCount_.load(std::memory_order_relaxed)));
                put("commit_max_us", std::to_string(commitMaxUs_.load(std::memory_order_relaxed)));
            }
            execWithRetry(db_, "COMMIT", live_ ? liveConfig_.maxBusyRetries : 0);
        } catch (const std::exception&) {
            sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
            failed_.store(true, std::memory_order_release);
            walFinalBytes_.store(currentWalSizeBytes(), std::memory_order_relaxed);
            closeMs_.store(
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - closeStart).count(),
                std::memory_order_relaxed);
            return false;
        }

        if (live_) {
            const auto ckptStart = std::chrono::steady_clock::now();
            int logFrames = 0, ckptFrames = 0;
            int rc = SQLITE_OK;
            const auto deadline = ckptStart + std::chrono::milliseconds(std::max(100, liveConfig_.finishBusyTimeoutMs));
            while (true) {
                rc = sqlite3_wal_checkpoint_v2(db_, nullptr, SQLITE_CHECKPOINT_TRUNCATE, &logFrames, &ckptFrames);
                const int base = rc & 0xFF;
                if (base != SQLITE_BUSY && base != SQLITE_LOCKED) break;
                busyRetries_.fetch_add(1, std::memory_order_relaxed);
                if (std::chrono::steady_clock::now() >= deadline) {
                    rc = sqlite3_wal_checkpoint_v2(db_, nullptr, SQLITE_CHECKPOINT_PASSIVE, &logFrames, &ckptFrames);
                    break;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(25));
            }
            const double ckptMs =
                std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - ckptStart).count();
            finalCheckpointMs_.store(ckptMs, std::memory_order_relaxed);
            finalCheckpointRc_.store(rc, std::memory_order_relaxed);
            finalLogFrames_.store(logFrames, std::memory_order_relaxed);
            finalCkptFrames_.store(ckptFrames, std::memory_order_relaxed);
            if (rc != SQLITE_OK) {
                lastSqliteError_.store(rc, std::memory_order_relaxed);
            }

            if (liveConfig_.switchToDeleteOnCleanFinish && (rc & 0xFF) == SQLITE_OK && logFrames == ckptFrames) {
                (void)sqlite3_exec(db_, "PRAGMA journal_mode = DELETE", nullptr, nullptr, nullptr);
            }
            refreshFinalJournalMode();
            walFinalBytes_.store(currentWalSizeBytes(), std::memory_order_relaxed);
        }

        closeMs_.store(
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - closeStart).count(),
            std::memory_order_relaxed);
        return true;
    }

    void close() noexcept {
        if (!db_) return;
        const auto start = closeStarted_ ? closeStartNs_ : std::chrono::steady_clock::now();
        drain();
        if (db_) {
            sqlite3_close(db_);
            db_ = nullptr;
        }
        walFinalBytes_.store(currentWalSizeBytes(), std::memory_order_relaxed);
        closeMs_.store(
            std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count(),
            std::memory_order_relaxed);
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

    void stopCheckpointer() {
        {
            std::lock_guard lock(ckptMutex_);
            ckptStop_ = true;
        }
        ckptCv_.notify_all();
        if (checkpointer_.joinable()) checkpointer_.join();
    }

    void setStopReasonIfEmpty(const std::string& reason, int rc = SQLITE_OK) {
        if (rc != SQLITE_OK) lastSqliteError_.store(rc, std::memory_order_relaxed);
        std::lock_guard lock(statsMutex_);
        if (stopReason_.empty()) stopReason_ = reason;
    }

    void check(int actual, int expected = SQLITE_OK) {
        if (actual != expected) {
            const int base = actual & 0xFF;
            if (base == SQLITE_FULL) setStopReasonIfEmpty("sqlite_full", actual);
            else if (base == SQLITE_BUSY || base == SQLITE_LOCKED) setStopReasonIfEmpty("sqlite_busy_timeout", actual);
            else setStopReasonIfEmpty("sqlite_error", actual);
            throw std::runtime_error(sqlite3_errmsg(db_));
        }
    }

    void sql(const char* query) { check(sqlite3_exec(db_, query, nullptr, nullptr, nullptr)); }

    void execFormatted(const char* fmt, int val) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), fmt, val);
        sql(buf);
    }

    void execFormatted(const char* fmt, unsigned long long val) {
        char buf[128];
        std::snprintf(buf, sizeof(buf), fmt, val);
        sql(buf);
    }

    void execWithRetry(sqlite3* conn, const char* query, int maxRetries) {
        for (int attempt = 0;; ++attempt) {
            const int rc = sqlite3_exec(conn, query, nullptr, nullptr, nullptr);
            if (rc == SQLITE_OK) return;
            const int base = rc & 0xFF;
            if ((base == SQLITE_BUSY || base == SQLITE_LOCKED) && attempt < maxRetries) {
                busyRetries_.fetch_add(1, std::memory_order_relaxed);
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                continue;
            }
            if (base == SQLITE_FULL) setStopReasonIfEmpty("sqlite_full", rc);
            else if (base == SQLITE_BUSY || base == SQLITE_LOCKED) setStopReasonIfEmpty("sqlite_busy_timeout", rc);
            else if (base == SQLITE_IOERR) setStopReasonIfEmpty("sqlite_ioerr", rc);
            else setStopReasonIfEmpty("sqlite_error", rc);
            throw std::runtime_error(sqlite3_errmsg(conn));
        }
    }

    void stepWithRetry(sqlite3_stmt* stmt, int expected, int maxRetries) {
        for (int attempt = 0;; ++attempt) {
            const int rc = sqlite3_step(stmt);
            if (rc == expected) return;
            const int base = rc & 0xFF;
            if ((base == SQLITE_BUSY || base == SQLITE_LOCKED) && attempt < maxRetries) {
                busyRetries_.fetch_add(1, std::memory_order_relaxed);
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
                continue;
            }
            if (base == SQLITE_FULL) setStopReasonIfEmpty("sqlite_full", rc);
            else if (base == SQLITE_BUSY || base == SQLITE_LOCKED) setStopReasonIfEmpty("sqlite_busy_timeout", rc);
            else if (base == SQLITE_IOERR) setStopReasonIfEmpty("sqlite_ioerr", rc);
            else setStopReasonIfEmpty("sqlite_error", rc);
            throw std::runtime_error(sqlite3_errmsg(db_));
        }
    }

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
        stepWithRetry(s, SQLITE_DONE, live_ ? liveConfig_.maxBusyRetries : 0);
        check(sqlite3_reset(s));
        check(sqlite3_clear_bindings(s));
    }

    void release(int bucket, size_t size) {
        queuedBytes_[bucket] -= size;
        --queuedRecords_[bucket];
    }

    uint64_t currentWalSizeBytes() const noexcept {
        std::error_code ec;
        const uint64_t sz = std::filesystem::file_size(walPath_, ec);
        return ec ? 0 : sz;
    }

    void updateWalPeak(uint64_t walBytes) noexcept {
        uint64_t prev = walPeakBytes_.load(std::memory_order_relaxed);
        while (walBytes > prev && !walPeakBytes_.compare_exchange_weak(prev, walBytes, std::memory_order_relaxed)) {
        }
    }

    bool checkStorageAndWal(bool wakeCheckpointer) noexcept {
        if (!live_) return true;
        std::error_code ec;
        const auto parent = dbPath_.parent_path().empty() ? std::filesystem::path(".") : dbPath_.parent_path();
        const auto space = std::filesystem::space(parent, ec);
        if (!ec) {
            freeBytesLast_.store(space.available, std::memory_order_relaxed);
            if (space.available < liveConfig_.minFreeBytes) {
                setStopReasonIfEmpty("low_disk_space");
                std::fprintf(stderr,
                    "ANDA Recorder: espacio libre insuficiente (%.2f GiB < %.2f GiB), deteniendo captura.\n",
                    space.available / double(1ULL << 30), liveConfig_.minFreeBytes / double(1ULL << 30));
                return false;
            }
        }
        const uint64_t walBytes = currentWalSizeBytes();
        updateWalPeak(walBytes);
        if (liveConfig_.walHardLimitBytes > 0 && walBytes >= liveConfig_.walHardLimitBytes) {
            setStopReasonIfEmpty("wal_hard_limit_exceeded");
            std::fprintf(stderr,
                "ANDA Recorder: archivo WAL alcanzó el límite duro (%.1f MiB >= %.1f MiB), deteniendo captura.\n",
                walBytes / double(1 << 20), liveConfig_.walHardLimitBytes / double(1 << 20));
            return false;
        }
        if (wakeCheckpointer && liveConfig_.checkpointTriggerBytes > 0 &&
            walBytes >= liveConfig_.checkpointTriggerBytes) {
            ckptCv_.notify_one();
        }
        return true;
    }

    void recordCommitDurationUs(uint64_t us) {
        commitCount_.fetch_add(1, std::memory_order_relaxed);
        uint64_t prev = commitMaxUs_.load(std::memory_order_relaxed);
        while (us > prev && !commitMaxUs_.compare_exchange_weak(prev, us, std::memory_order_relaxed)) {
        }
        std::lock_guard lock(statsMutex_);
        if (commitDurationsUs_.size() < 200000) {
            commitDurationsUs_.push_back(static_cast<uint32_t>(std::min<uint64_t>(us, UINT32_MAX)));
        }
    }

    void refreshFinalJournalMode() noexcept {
        if (!db_) return;
        sqlite3_stmt* stmt = nullptr;
        if (sqlite3_prepare_v2(db_, "PRAGMA journal_mode", -1, &stmt, nullptr) == SQLITE_OK) {
            if (sqlite3_step(stmt) == SQLITE_ROW) {
                const unsigned char* txt = sqlite3_column_text(stmt, 0);
                if (txt) {
                    std::lock_guard lock(statsMutex_);
                    finalJournalMode_ = reinterpret_cast<const char*>(txt);
                }
            }
            sqlite3_finalize(stmt);
        }
    }

    void checkpointLoop() noexcept {
        sqlite3* ckptDb = nullptr;
        if (sqlite3_open_v2(dbPath_.c_str(), &ckptDb, SQLITE_OPEN_READWRITE, nullptr) != SQLITE_OK) {
            std::fprintf(stderr, "ANDA Recorder: no se pudo abrir conexión checkpointer: %s\n",
                         ckptDb ? sqlite3_errmsg(ckptDb) : "oom");
            if (ckptDb) sqlite3_close(ckptDb);
            return;
        }
        sqlite3_busy_timeout(ckptDb, liveConfig_.ckptBusyTimeoutMs);
        sqlite3_exec(ckptDb, "PRAGMA wal_autocheckpoint = 0", nullptr, nullptr, nullptr);

        int consecutiveStarved = 0;
        int prevCkptFrames = 0;
        const auto interval = std::chrono::milliseconds(std::max(100, liveConfig_.checkpointIntervalMs));

        while (!failed()) {
            {
                std::unique_lock lock(ckptMutex_);
                ckptCv_.wait_for(lock, interval, [this] {
                    return ckptStop_ || failed();
                });
                if (ckptStop_ || failed()) break;
            }

            if (!checkStorageAndWal(false)) {
                failed_.store(true, std::memory_order_release);
                disarm();
                cv_.notify_all();
                break;
            }

            int logFrames = 0, ckptFrames = 0;
            const int rc = sqlite3_wal_checkpoint_v2(
                ckptDb, nullptr, SQLITE_CHECKPOINT_PASSIVE, &logFrames, &ckptFrames);
            checkpointsAttempted_.fetch_add(1, std::memory_order_relaxed);
            const int base = rc & 0xFF;
            if (base == SQLITE_OK) {
                checkpointsOk_.fetch_add(1, std::memory_order_relaxed);
            } else if (base == SQLITE_BUSY || base == SQLITE_LOCKED) {
                checkpointsBusy_.fetch_add(1, std::memory_order_relaxed);
            } else if (base == SQLITE_FULL) {
                setStopReasonIfEmpty("sqlite_full", rc);
                failed_.store(true, std::memory_order_release);
                disarm();
                cv_.notify_all();
                break;
            } else {
                lastSqliteError_.store(rc, std::memory_order_relaxed);
            }

            const uint64_t walBytes = currentWalSizeBytes();
            updateWalPeak(walBytes);

            const bool incomplete = (logFrames > 0 && ckptFrames < logFrames);
            const bool noProgress =
                incomplete && (ckptFrames <= prevCkptFrames || walBytes >= liveConfig_.walSoftLimitBytes);
            const bool busyBlock = (base == SQLITE_BUSY || base == SQLITE_LOCKED);
            if (busyBlock || noProgress) {
                ++consecutiveStarved;
            } else {
                consecutiveStarved = 0;
            }
            prevCkptFrames = ckptFrames;

            if (consecutiveStarved >= liveConfig_.starvationThreshold) {
                starvationEvents_.fetch_add(1, std::memory_order_relaxed);
                if (consecutiveStarved == liveConfig_.starvationThreshold ||
                    consecutiveStarved % liveConfig_.starvationThreshold == 0) {
                    std::fprintf(stderr,
                        "ANDA Recorder: checkpoint starvation detectada (wal=%.1f MiB, frames=%d/%d, racha=%d)\n",
                        walBytes / double(1 << 20), ckptFrames, logFrames, consecutiveStarved);
                }
                if ((liveConfig_.starvationMaxWalBytes > 0 && walBytes >= liveConfig_.starvationMaxWalBytes) ||
                    (liveConfig_.walHardLimitBytes > 0 && walBytes >= liveConfig_.walHardLimitBytes)) {
                    setStopReasonIfEmpty("wal_checkpoint_starvation", rc);
                    failed_.store(true, std::memory_order_release);
                    disarm();
                    cv_.notify_all();
                    break;
                }
            }
        }
        sqlite3_close(ckptDb);
    }

    void writeLoop() noexcept {
        bool pending = false;
        try {
            using namespace std::chrono;
            Statement s(db_, "INSERT INTO events VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?)");
            auto deadline = steady_clock::now();
            auto nextMonitor = deadline;
            while (true) {
                std::shared_ptr<Event> event;
                {
                    std::unique_lock lock(mutex_);
                    const auto ready = [this] { return done_ || failed() || !queue_.empty(); };
                    if (pending) cv_.wait_until(lock, deadline, ready);
                    else cv_.wait(lock, ready);
                    if (failed()) break;
                    if (!queue_.empty()) {
                        event = std::move(queue_.front());
                        queue_.pop_front();
                    } else if (done_) {
                        break;
                    }
                }
                if (event) {
                    if (!pending) {
                        execWithRetry(db_, "BEGIN", live_ ? liveConfig_.maxBusyRetries : 0);
                        deadline = steady_clock::now() + (live_ ? milliseconds(40) : milliseconds(1000));
                        pending = true;
                    }
                    write(s.ptr, *event);
                    ++counters_[event->stream].written;
                    std::lock_guard lock(mutex_);
                    release(isImage(event->stream) ? event->stream : 0, event->data.size());
                }
                const auto now = steady_clock::now();
                if (pending && now >= deadline) {
                    const auto c0 = steady_clock::now();
                    execWithRetry(db_, "COMMIT", live_ ? liveConfig_.maxBusyRetries : 0);
                    const uint64_t commitUs =
                        static_cast<uint64_t>(duration_cast<microseconds>(steady_clock::now() - c0).count());
                    recordCommitDurationUs(commitUs);
                    pending = false;
                    if (live_ && now >= nextMonitor) {
                        nextMonitor = now + milliseconds(500);
                        if (!checkStorageAndWal(liveConfig_.mode == LiveWalMode::NormalAsyncCheckpoint)) {
                            failed_.store(true, std::memory_order_release);
                            disarm();
                            break;
                        }
                    }
                } else if (live_ && now >= nextMonitor) {
                    nextMonitor = now + milliseconds(500);
                    if (!checkStorageAndWal(liveConfig_.mode == LiveWalMode::NormalAsyncCheckpoint)) {
                        failed_.store(true, std::memory_order_release);
                        disarm();
                        break;
                    }
                }
            }
            if (pending) {
                if (failed()) {
                    sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
                } else {
                    const auto c0 = steady_clock::now();
                    execWithRetry(db_, "COMMIT", live_ ? liveConfig_.maxBusyRetries : 0);
                    const uint64_t commitUs =
                        static_cast<uint64_t>(duration_cast<microseconds>(steady_clock::now() - c0).count());
                    recordCommitDurationUs(commitUs);
                }
            }
        } catch (const std::exception& error) {
            std::fprintf(stderr, "Error de escritura SQLite: %s\n", error.what());
            setStopReasonIfEmpty("sqlite_write_error", db_ ? sqlite3_errcode(db_) : SQLITE_ERROR);
            failed_.store(true, std::memory_order_release);
            disarm();
            if (pending && db_) sqlite3_exec(db_, "ROLLBACK", nullptr, nullptr, nullptr);
        }
        ckptCv_.notify_all();
    }

    sqlite3* db_ = nullptr;
    const bool preview_;
    const bool live_;
    const LiveConfig liveConfig_;
    const size_t imageLimit_;
    const std::filesystem::path dbPath_;
    const std::filesystem::path walPath_;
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

    std::mutex ckptMutex_;
    std::condition_variable ckptCv_;
    bool ckptStop_ = false;
    std::thread checkpointer_;

    mutable std::mutex statsMutex_;
    std::string stopReason_;
    std::string finalJournalMode_;
    std::vector<uint32_t> commitDurationsUs_;
    std::atomic<uint64_t> walPeakBytes_{0}, walFinalBytes_{0}, freeBytesLast_{0};
    std::atomic<uint64_t> checkpointsAttempted_{0}, checkpointsOk_{0}, checkpointsBusy_{0};
    std::atomic<uint64_t> starvationEvents_{0}, busyRetries_{0};
    std::atomic<int> lastSqliteError_{SQLITE_OK}, finalCheckpointRc_{SQLITE_OK};
    std::atomic<int> finalLogFrames_{0}, finalCkptFrames_{0};
    std::atomic<uint64_t> commitCount_{0}, commitMaxUs_{0};
    std::atomic<double> finalCheckpointMs_{0.0}, closeMs_{0.0};
    bool closeStarted_ = false;
    std::chrono::steady_clock::time_point closeStartNs_{};
};

} // namespace anda
