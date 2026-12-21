#include "../store.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <iostream>
#include <numeric>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

using namespace anda;
using namespace std::chrono;
namespace fs = std::filesystem;

namespace {

uint64_t monotonicNs() {
    return static_cast<uint64_t>(
        duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count());
}

struct Options {
    fs::path dbPath;
    std::string mode = "C";
    double rateMbps = 19.0;
    double durationS = 15.0;
    double fps = 25.0;
    int ckptIntervalMs = 2000;
    uint64_t walTriggerMb = 64;
    uint64_t walSoftMb = 256;
    uint64_t walHardMb = 512;
    uint64_t minFreeMb = 5120;
    int starvationThreshold = 5;
    uint64_t starvationWalMb = 256;
    uint64_t maxPageCount = 0;
    double sigkillAfterS = 0.0;
};

Options parseArgs(int argc, char** argv) {
    Options opt;
    for (int i = 1; i < argc; ++i) {
        const std::string arg(argv[i]);
        auto needVal = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::fprintf(stderr, "Missing value for %s\n", flag);
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--db") opt.dbPath = needVal("--db");
        else if (arg == "--mode") opt.mode = needVal("--mode");
        else if (arg == "--rate-mbps") opt.rateMbps = std::stod(needVal("--rate-mbps"));
        else if (arg == "--duration-s") opt.durationS = std::stod(needVal("--duration-s"));
        else if (arg == "--fps") opt.fps = std::stod(needVal("--fps"));
        else if (arg == "--ckpt-interval-ms") opt.ckptIntervalMs = std::stoi(needVal("--ckpt-interval-ms"));
        else if (arg == "--wal-trigger-mb") opt.walTriggerMb = std::stoull(needVal("--wal-trigger-mb"));
        else if (arg == "--wal-soft-mb") opt.walSoftMb = std::stoull(needVal("--wal-soft-mb"));
        else if (arg == "--wal-hard-mb") opt.walHardMb = std::stoull(needVal("--wal-hard-mb"));
        else if (arg == "--min-free-mb") opt.minFreeMb = std::stoull(needVal("--min-free-mb"));
        else if (arg == "--starvation-threshold") opt.starvationThreshold = std::stoi(needVal("--starvation-threshold"));
        else if (arg == "--starvation-wal-mb") opt.starvationWalMb = std::stoull(needVal("--starvation-wal-mb"));
        else if (arg == "--max-page-count") opt.maxPageCount = std::stoull(needVal("--max-page-count"));
        else if (arg == "--sigkill-after-s") opt.sigkillAfterS = std::stod(needVal("--sigkill-after-s"));
        else {
            std::fprintf(stderr, "Unknown flag: %s\n", arg.c_str());
            std::exit(2);
        }
    }
    if (opt.dbPath.empty()) {
        std::fprintf(stderr, "--db is required\n");
        std::exit(2);
    }
    return opt;
}

uint32_t percentileUs(std::vector<uint32_t> values, double pct) {
    if (values.empty()) return 0;
    std::sort(values.begin(), values.end());
    const size_t idx = static_cast<size_t>((pct / 100.0) * (values.size() - 1));
    return values[std::min(idx, values.size() - 1)];
}

std::string jsonEscape(const std::string& in) {
    std::string out;
    out.reserve(in.size());
    for (char c : in) {
        if (c == '"' || c == '\\') out.push_back('\\');
        if (c == '\n') {
            out += "\\n";
        } else {
            out.push_back(c);
        }
    }
    return out;
}

} // namespace

int main(int argc, char** argv) {
    const Options opt = parseArgs(argc, argv);

    bool live = true;
    LiveConfig cfg;
    cfg.checkpointIntervalMs = opt.ckptIntervalMs;
    cfg.checkpointTriggerBytes = opt.walTriggerMb << 20;
    cfg.walSoftLimitBytes = opt.walSoftMb << 20;
    cfg.walHardLimitBytes = opt.walHardMb << 20;
    cfg.minFreeBytes = opt.minFreeMb << 20;
    cfg.starvationThreshold = opt.starvationThreshold;
    cfg.starvationMaxWalBytes = opt.starvationWalMb << 20;
    cfg.maxPageCount = opt.maxPageCount;

    if (opt.mode == "A") {
        cfg.mode = LiveWalMode::FullAuto;
        cfg.autocheckpointPages = 8192;
    } else if (opt.mode == "B8192") {
        cfg.mode = LiveWalMode::NormalAuto;
        cfg.autocheckpointPages = 8192;
    } else if (opt.mode == "B16384") {
        cfg.mode = LiveWalMode::NormalAuto;
        cfg.autocheckpointPages = 16384;
    } else if (opt.mode == "C") {
        cfg.mode = LiveWalMode::NormalAsyncCheckpoint;
    } else if (opt.mode == "delete") {
        live = false;
    } else {
        std::fprintf(stderr, "Invalid --mode %s (expected A|B8192|B16384|C|delete)\n", opt.mode.c_str());
        return 2;
    }

    if (!opt.dbPath.parent_path().empty()) {
        fs::create_directories(opt.dbPath.parent_path());
    }

    const int w = 640, h = 480;
    const size_t planeSize = static_cast<size_t>(w) * h;
    const size_t stereoPairBytes = planeSize * 2;
    const double bytesPerSecTarget = opt.rateMbps * 1024.0 * 1024.0;
    const double bytesPerTick = bytesPerSecTarget / opt.fps;
    const size_t rgbBytes = static_cast<size_t>(std::max<double>(16384.0, bytesPerTick - stereoPairBytes));

    std::vector<uint8_t> left(planeSize, 90);
    std::vector<uint8_t> right(planeSize, 130);
    std::vector<uint8_t> jpeg(rgbBytes, 0x5a);
    jpeg[0] = 0xff;
    jpeg[1] = 0xd8;
    jpeg[jpeg.size() - 2] = 0xff;
    jpeg.back() = 0xd9;

    Store store(opt.dbPath, false, 32 << 20, live, cfg);
    store.put("source", "synthetic_benchmark");
    store.put("capture_mode", "stereo_rgb");
    store.put("profile", "ECO");
    store.put("recorder_commit", "benchmark");
    store.put("sdk_runtime_version", "synthetic");

    const uint64_t beginNs = monotonicNs();
    store.put("start_host_ns", std::to_string(beginNs));
    store.arm(beginNs);

    std::atomic<bool> sampling{true};
    std::atomic<uint64_t> observedWalPeakBytes{0};
    const fs::path walPath(opt.dbPath.string() + "-wal");
    std::thread sampler([&] {
        while (sampling.load(std::memory_order_relaxed)) {
            std::error_code ec;
            const uint64_t sz = fs::file_size(walPath, ec);
            if (!ec) {
                uint64_t prev = observedWalPeakBytes.load(std::memory_order_relaxed);
                while (sz > prev &&
                       !observedWalPeakBytes.compare_exchange_weak(prev, sz, std::memory_order_relaxed)) {
                }
            }
            std::this_thread::sleep_for(milliseconds(50));
        }
    });

    const auto start = steady_clock::now();
    const auto until = start + duration_cast<nanoseconds>(duration<double>(opt.durationS));
    const auto period = duration_cast<nanoseconds>(duration<double>(1.0 / opt.fps));
    auto nextTick = start;

    uint64_t sentFrames = 0;
    uint64_t lastStereoNs = beginNs;
    uint64_t lastRgbNs = beginNs;
    double maxStereoGapMs = 0.0;
    double maxRgbGapMs = 0.0;
    double maxCaptureCallMs = 0.0;

    while (!store.failed() && steady_clock::now() < until) {
        const auto now = steady_clock::now();
        if (opt.sigkillAfterS > 0.0 &&
            duration<double>(now - start).count() >= opt.sigkillAfterS) {
            std::this_thread::sleep_for(milliseconds(60));
            std::raise(SIGKILL);
        }

        const uint64_t tsStereo = monotonicNs();
        maxStereoGapMs = std::max(maxStereoGapMs, (tsStereo - lastStereoNs) / 1e6);
        lastStereoNs = tsStereo;

        Event stereo(Stereo, tsStereo);
        stereo.width = w;
        stereo.height = h;
        stereo.mask = 3;
        stereo.sdkTime = tsStereo / 1e9;

        const auto cap0 = steady_clock::now();
        store.capture(stereo, true, {{{left.data(), planeSize}, {right.data(), planeSize}}});

        const uint64_t tsRgb = monotonicNs();
        maxRgbGapMs = std::max(maxRgbGapMs, (tsRgb - lastRgbNs) / 1e6);
        lastRgbNs = tsRgb;

        Event rgb(RGB, tsRgb);
        rgb.width = 1920;
        rgb.height = 1080;
        rgb.sdkNs = tsRgb;
        rgb.sdkSequence = sentFrames;
        store.capture(rgb, true, {{{jpeg.data(), jpeg.size()}}});
        const double capMs = duration<double, std::milli>(steady_clock::now() - cap0).count();
        maxCaptureCallMs = std::max(maxCaptureCallMs, capMs);

        ++sentFrames;
        nextTick += period;
        const auto after = steady_clock::now();
        if (nextTick > after && nextTick < until) {
            std::this_thread::sleep_until(nextTick);
        } else if (after < until && nextTick < after) {
            nextTick = after;
        } else if (nextTick >= until) {
            break;
        }
    }

    store.disarm();
    const double runElapsedS = duration<double>(steady_clock::now() - start).count();
    const uint64_t endNs = monotonicNs();
    store.drain();
    sampling.store(false, std::memory_order_relaxed);
    if (sampler.joinable()) sampler.join();

    if (!store.failed()) {
        try {
            store.put("end_host_ns", std::to_string(endNs));
        } catch (...) {
        }
    } else if (!store.stopReason().empty() && store.stopReason() != "sqlite_full") {
        try {
            store.put("wal_stop_reason", store.stopReason());
            store.put("end_host_ns", std::to_string(endNs));
        } catch (...) {
        }
    }

    const bool finishedOk = store.finish(store.failed() ? "failed" : "complete");
    store.close();
    const StoreStats st = store.stats();

    std::error_code ec;
    const uint64_t dbFinalBytes = fs::file_size(opt.dbPath, ec);
    const uint64_t shmFinalBytes = fs::file_size(fs::path(opt.dbPath.string() + "-shm"), ec);

    const uint64_t totalBytesSent = sentFrames * (stereoPairBytes + rgbBytes);
    const double achievedMbps = runElapsedS > 0.0 ? (totalBytesSent / (1024.0 * 1024.0)) / runElapsedS : 0.0;
    const uint64_t peakWal = std::max(st.walPeakBytes, observedWalPeakBytes.load(std::memory_order_relaxed));

    const uint32_t p50 = percentileUs(st.commitDurationsUs, 50.0);
    const uint32_t p95 = percentileUs(st.commitDurationsUs, 95.0);
    const uint32_t p99 = percentileUs(st.commitDurationsUs, 99.0);

    std::cout << "{\n"
              << "  \"mode\": \"" << jsonEscape(opt.mode) << "\",\n"
              << "  \"wal_mode_name\": \"" << jsonEscape(st.walModeName) << "\",\n"
              << "  \"finished_ok\": " << (finishedOk ? "true" : "false") << ",\n"
              << "  \"failed\": " << (store.failed() ? "true" : "false") << ",\n"
              << "  \"stop_reason\": \"" << jsonEscape(st.stopReason) << "\",\n"
              << "  \"final_journal_mode\": \"" << jsonEscape(st.finalJournalMode) << "\",\n"
              << "  \"elapsed_s\": " << runElapsedS << ",\n"
              << "  \"target_rate_mbps\": " << opt.rateMbps << ",\n"
              << "  \"achieved_rate_mbps\": " << achievedMbps << ",\n"
              << "  \"frames_sent_per_stream\": " << sentFrames << ",\n"
              << "  \"bytes_sent_total\": " << totalBytesSent << ",\n"
              << "  \"max_stereo_gap_ms\": " << maxStereoGapMs << ",\n"
              << "  \"max_rgb_gap_ms\": " << maxRgbGapMs << ",\n"
              << "  \"max_capture_call_ms\": " << maxCaptureCallMs << ",\n"
              << "  \"commit_count\": " << st.commitCount << ",\n"
              << "  \"commit_p50_us\": " << p50 << ",\n"
              << "  \"commit_p95_us\": " << p95 << ",\n"
              << "  \"commit_p99_us\": " << p99 << ",\n"
              << "  \"commit_max_us\": " << st.commitMaxUs << ",\n"
              << "  \"wal_peak_bytes\": " << peakWal << ",\n"
              << "  \"wal_final_bytes\": " << st.walFinalBytes << ",\n"
              << "  \"db_final_bytes\": " << dbFinalBytes << ",\n"
              << "  \"shm_final_bytes\": " << shmFinalBytes << ",\n"
              << "  \"checkpoints_attempted\": " << st.checkpointsAttempted << ",\n"
              << "  \"checkpoints_ok\": " << st.checkpointsOk << ",\n"
              << "  \"checkpoints_busy\": " << st.checkpointsBusy << ",\n"
              << "  \"starvation_events\": " << st.starvationEvents << ",\n"
              << "  \"busy_retries\": " << st.busyRetries << ",\n"
              << "  \"last_sqlite_error\": " << st.lastSqliteError << ",\n"
              << "  \"final_checkpoint_rc\": " << st.finalCheckpointRc << ",\n"
              << "  \"final_log_frames\": " << st.finalLogFrames << ",\n"
              << "  \"final_ckpt_frames\": " << st.finalCkptFrames << ",\n"
              << "  \"final_checkpoint_ms\": " << st.finalCheckpointMs << ",\n"
              << "  \"close_ms\": " << st.closeMs << "\n"
              << "}\n";

    return finishedOk ? 0 : 2;
}
