#pragma once

#include "carina_health.hpp"

#include <sys/types.h>

#include <string>
#include <vector>

namespace carina {

using Log = void (*)(const char*, ...);

class OwnerProcess {
public:
    OwnerProcess(std::string executable, std::vector<std::string> args, bool observe,
                 bool require_vio, Log log, Deadlines limits = {});
    OwnerProcess(const OwnerProcess&) = delete;
    OwnerProcess& operator=(const OwnerProcess&) = delete;

    Health tick(uint64_t now, bool predict, bool manual_reset);
    void stop();
    uint64_t epoch() const { return epoch_; }
    pid_t pid() const { return pid_; }
    const Snapshot& latest() const { return sample_; }
    const Imu& imu() const { return imu_; }
    const Snapshot& counts() const { return totals_; }

private:
    void launch(uint64_t now);
    bool reap();
    void request(Recovery action, const char* reason, uint64_t now, bool predict);
    void backoff(uint64_t now);
    Health report(Health state);

    std::string executable_;
    std::vector<std::string> args_;
    bool observe_;
    Log log_;
    TrackingHealth health_;
    pid_t pid_ = -1;
    int fd_ = -1;
    bool attempted_ = false, display_ready_ = false, stopping_ = false, predict_ = false;
    uint64_t epoch_ = 0, retry_at_ = 0, kill_at_ = 0;
    uint64_t failures_ = 0;
    const char* state_ = "";
    Snapshot sample_{}, previous_counts_{}, totals_{};
    Imu imu_{};
};

std::string sibling_owner(const char* argv0);

}  // namespace carina
