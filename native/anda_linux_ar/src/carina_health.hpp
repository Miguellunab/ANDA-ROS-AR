#pragma once

#include "carina_ipc.hpp"

namespace carina {

constexpr uint64_t ms(uint64_t n) { return n * 1000000; }
constexpr uint64_t pose_max_age = ms(150);

inline bool fresh(uint64_t now, uint64_t sample, uint64_t age) {
    return sample != 0 && sample <= now && now - sample <= age;
}

struct Deadlines {
    uint64_t startup = ms(12000);
    uint64_t reset = ms(2500);
    uint64_t recreate = ms(10000);
    uint64_t getter = ms(1200);
    uint64_t transport = ms(2000);
    uint64_t cold_tracking = ms(65000);
    uint64_t reset_tracking = ms(18000);
    uint64_t tracking_loss = ms(6000);
    uint64_t stable = ms(500);
    uint64_t recovered = ms(5000);
};

enum class Recovery { none, reset, recreate, restart };

struct Health {
    bool usable = false;
    bool sustained = false;
    const char* state = "starting";
    Recovery action = Recovery::none;
};

class TrackingHealth {
public:
    explicit TrackingHealth(bool require_vio, Deadlines limits = {})
        : require_vio_(require_vio), limits_(limits) {}

    void begin(Action operation, uint64_t now) {
        operation_ = operation;
        started_ = now;
        first_poll_ = good_since_ = lost_since_ = 0;
        ever_stable_ = false;
    }

    Health update(const Snapshot& s, uint64_t now) {
        if (!s.done_ns) {
            const auto limit = operation_ == Action::reset ? limits_.reset :
                               operation_ == Action::recreate ? limits_.recreate : limits_.startup;
            return {false, false, "waiting_for_owner",
                    now - started_ >= limit ? Recovery::restart : Recovery::none};
        }

        if (!first_poll_) first_poll_ = s.done_ns;
        const bool poll = fresh(now, s.done_ns, pose_max_age);
        const bool imu = fresh(now, s.imu_ns, ms(120));
        const bool stereo = fresh(now, s.stereo_ns, ms(300));
        const bool vio = !require_vio_ || fresh(now, s.vio_ns, ms(500));
        const bool good = poll && imu && stereo && vio &&
                          fresh(now, s.pose_ns, pose_max_age) &&
                          s.rc == 0 && s.status == 0 && valid_pose(s.pose);
        if (good) {
            if (!good_since_) good_since_ = now;
            const bool stable = now - good_since_ >= limits_.stable;
            const bool sustained = now - good_since_ >= limits_.recovered;
            if (stable) {
                ever_stable_ = true;
                lost_since_ = 0;
            }
            if (sustained) operation_ = Action::poll;
            if (stable) return {true, sustained, "tracking", Recovery::none};
        } else {
            good_since_ = 0;
        }
        if (!lost_since_) lost_since_ = now;
        if (!fresh(now, s.done_ns, limits_.getter)) {
            return {false, false, "getter_timeout", Recovery::restart};
        }

        // Count age since this provider's first poll until each sensor first advances.
        const uint64_t imu_ref = s.imu_ns ? s.imu_ns : first_poll_;
        const uint64_t stereo_ref = s.stereo_ns ? s.stereo_ns : first_poll_;
        if (now - imu_ref >= limits_.transport || now - stereo_ref >= limits_.transport) {
            return {false, false, now - imu_ref >= limits_.transport ? "imu_timeout" : "stereo_timeout",
                    operation_ == Action::recreate ? Recovery::restart : Recovery::recreate};
        }

        const uint64_t wait = operation_ == Action::recreate ? limits_.cold_tracking :
                              operation_ == Action::reset ? limits_.reset_tracking :
                              ever_stable_ ? limits_.tracking_loss : limits_.cold_tracking;
        const auto next = operation_ == Action::recreate ? Recovery::restart :
                          operation_ == Action::reset ? Recovery::recreate : Recovery::reset;
        const uint64_t since = ever_stable_ ? lost_since_ : first_poll_;
        return {false, false, good ? "validating" : (!imu || !stereo ? "waiting_for_sensors" : "acquiring"),
                !good && now - since >= wait ? next : Recovery::none};
    }

private:
    bool require_vio_;
    Deadlines limits_;
    Action operation_ = Action::poll;
    uint64_t started_ = 0, first_poll_ = 0, good_since_ = 0, lost_since_ = 0;
    bool ever_stable_ = false;
};

}  // namespace carina
