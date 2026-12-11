#pragma once

#include <sys/socket.h>

#include <cmath>
#include <cstdint>
#include <type_traits>

namespace carina {

constexpr int owner_fd = 3;

enum class Action : uint32_t { poll, reset, recreate };

struct Command {
    uint64_t epoch;
    Action action;
    bool predict;
};

struct Imu {
    float values[6]{};
    double sdk_ts = 0.0;
    double acc_sum[3]{};
    double gyr_sq_sum = 0.0;
    double jerk_max = 0.0;
    uint32_t count = 0;
};

struct Snapshot {
    uint64_t epoch = 0;
    uint64_t req_ns = 0;
    uint64_t done_ns = 0;
    uint64_t pose_ns = 0;
    uint64_t imu_ns = 0;
    uint64_t stereo_ns = 0;
    uint64_t vio_ns = 0;
    uint64_t imu_count = 0, stereo_count = 0, rgb_count = 0, rgb_sent = 0;
    int32_t rc = -1, status = 1, pred_rc = -1, pred_status = 1;
    int32_t stereo_w = 0, stereo_h = 0;
    double stereo_mean_l = 0.0, stereo_mean_r = 0.0;
    float pose[7]{0, 0, 0, 1, 0, 0, 0};
    float pred[7]{0, 0, 0, 1, 0, 0, 0};
    Imu imu;
};

static_assert(std::is_trivially_copyable_v<Snapshot> && sizeof(Snapshot) < 512);
static_assert(std::is_trivially_copyable_v<Command>);

inline void accumulate(Imu& dst, const Imu& src) {
    if (src.count == 0) return;
    for (int k = 0; k < 6; ++k) dst.values[k] = src.values[k];
    dst.sdk_ts = src.sdk_ts;
    for (int k = 0; k < 3; ++k) dst.acc_sum[k] += src.acc_sum[k];
    dst.gyr_sq_sum += src.gyr_sq_sum;
    if (dst.jerk_max < src.jerk_max) dst.jerk_max = src.jerk_max;
    dst.count += src.count;
}

inline bool valid_pose(const float (&pose)[7]) {
    for (float x : pose) {
        if (!std::isfinite(x)) return false;
    }
    double q2 = 0;
    for (int k = 3; k < 7; ++k) q2 += double(pose[k]) * pose[k];
    return q2 >= 0.9 && q2 <= 1.1;
}

}  // namespace carina
