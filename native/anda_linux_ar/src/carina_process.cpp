#include "carina_process.hpp"

#include <fcntl.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
#ifdef __APPLE__
#include <mach-o/dyld.h>
#endif

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <csignal>
#include <cstring>
#include <filesystem>
#include <thread>
#include <utility>

extern char** environ;

namespace carina {

static uint64_t now_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}

std::string sibling_owner(const char* argv0) {
    std::filesystem::path exe(argv0);
    std::error_code ec;
#if defined(__linux__)
    const auto actual = std::filesystem::read_symlink("/proc/self/exe", ec);
    if (!ec) exe = actual;
#elif defined(__APPLE__)
    uint32_t size = 0;
    _NSGetExecutablePath(nullptr, &size);
    std::string actual(size, '\0');
    if (_NSGetExecutablePath(actual.data(), &size) == 0) exe = actual.c_str();
#endif
    const auto canonical = std::filesystem::canonical(exe, ec);
    return ((ec ? std::filesystem::absolute(exe) : canonical).parent_path() / "anda_carina_owner").string();
}

OwnerProcess::OwnerProcess(std::string executable, std::vector<std::string> args, bool observe,
                           bool require_vio, Log log, Deadlines limits)
    : executable_(std::move(executable)), args_(std::move(args)), observe_(observe),
      log_(log), health_(require_vio, limits) {}

void OwnerProcess::launch(uint64_t now) {
    attempted_ = true;
    epoch_ = now;
    sample_ = {};
    previous_counts_ = {};
    stopping_ = false;
    predict_ = false;

    int pair[2];
    if (socketpair(AF_UNIX, SOCK_DGRAM, 0, pair) != 0) {
        log_("Carina IPC socketpair: %s", std::strerror(errno));
        backoff(now);
        return;
    }
    // Put the spawn source above fd 3 even if the socketpair was allocated there.
    const int child = fcntl(pair[1], F_DUPFD_CLOEXEC, owner_fd + 1);
    close(pair[1]);
    fd_ = pair[0];
    if (child < 0 || fcntl(fd_, F_SETFD, FD_CLOEXEC) == -1 ||
        fcntl(fd_, F_SETFL, O_NONBLOCK) == -1 ||
        fcntl(child, F_SETFL, O_NONBLOCK) == -1) {
        log_("Carina IPC fcntl: %s", std::strerror(errno));
        if (child >= 0) close(child);
        close(fd_);
        fd_ = -1;
        backoff(now);
        return;
    }

    posix_spawn_file_actions_t actions;
    int error = posix_spawn_file_actions_init(&actions);
    if (!error) {
        // The parent endpoint can itself be 3, so close it before dup2.
        error = posix_spawn_file_actions_addclose(&actions, fd_);
        if (!error) error = posix_spawn_file_actions_adddup2(&actions, child, owner_fd);
        if (!error) error = posix_spawn_file_actions_addclose(&actions, child);
#if defined(__GLIBC__) && defined(__GLIBC_PREREQ)
#if __GLIBC_PREREQ(2, 34)
        if (!error) error = posix_spawn_file_actions_addclosefrom_np(&actions, owner_fd + 1);
#endif
#endif
        if (!error) {
            std::vector<std::string> argv{executable_, std::to_string(getpid()), std::to_string(epoch_),
                                          display_ready_ ? "0" : "1"};
            argv.insert(argv.end(), args_.begin(), args_.end());
            std::vector<char*> raw;
            for (auto& arg : argv) raw.push_back(arg.data());
            raw.push_back(nullptr);
            // Give the supervisor exclusive responsibility for forwarding shutdown.
            posix_spawnattr_t attrs;
            error = posix_spawnattr_init(&attrs);
            if (!error) {
                error = posix_spawnattr_setpgroup(&attrs, 0);
                short flags = POSIX_SPAWN_SETPGROUP;
#ifdef POSIX_SPAWN_CLOEXEC_DEFAULT
                flags |= POSIX_SPAWN_CLOEXEC_DEFAULT;
#endif
                if (!error) error = posix_spawnattr_setflags(&attrs, flags);
                if (!error) error = posix_spawn(&pid_, executable_.c_str(), &actions, &attrs, raw.data(), environ);
                posix_spawnattr_destroy(&attrs);
            }
        }
        posix_spawn_file_actions_destroy(&actions);
    }
    close(child);
    if (error) {
        log_("Carina owner spawn: %s (%s)", std::strerror(error), executable_.c_str());
        pid_ = -1;
        close(fd_);
        fd_ = -1;
        backoff(now);
        return;
    }
    health_.begin(Action::poll, now);
    log_("Carina owner spawned pid=%d epoch=%llu", static_cast<int>(pid_),
         static_cast<unsigned long long>(epoch_));
}

bool OwnerProcess::reap() {
    int status = 0;
    const auto result = waitpid(pid_, &status, WNOHANG);
    if (result != pid_ && !(result < 0 && errno == ECHILD)) return false;
    log_("Carina owner exited pid=%d status=%d", static_cast<int>(pid_), status);
    pid_ = -1;
    close(fd_);
    fd_ = -1;
    sample_ = {};
    imu_ = {};
    return true;
}

void OwnerProcess::backoff(uint64_t now) {
    const uint64_t delay = uint64_t{1} << std::min<uint64_t>(failures_++, 4);
    retry_at_ = now + ms(delay * 1000);
    log_("Carina owner retry in %llu s", static_cast<unsigned long long>(delay));
}

void OwnerProcess::request(Recovery action, const char* reason, uint64_t now, bool predict) {
    const auto next_epoch = now;
    if (action != Recovery::restart) {
        const auto op = action == Recovery::reset ? Action::reset : Action::recreate;
        const Command cmd{next_epoch, op, predict};
        if (send(fd_, &cmd, sizeof(cmd), 0) == sizeof(cmd)) {
            log_("Carina %s requested (%s) epoch=%llu", op == Action::reset ? "L1" : "L2",
                 reason, static_cast<unsigned long long>(next_epoch));
            predict_ = predict;
            sample_ = {};
            imu_ = {};
            epoch_ = next_epoch;
            health_.begin(op, now);
            return;
        }
        reason = "owner_command_failed";
    }
    log_("Carina L3 requested (%s) pid=%d", reason, static_cast<int>(pid_));
    sample_ = {};
    imu_ = {};
    epoch_ = next_epoch;
    stopping_ = true;
    // A call with an expired deadline or an unresponsive getter has already had its grace.
    const bool blocked = std::strcmp(reason, "waiting_for_owner") == 0 ||
                         std::strcmp(reason, "getter_timeout") == 0 ||
                         std::strcmp(reason, "owner_command_failed") == 0;
    kill(pid_, blocked ? SIGKILL : SIGTERM);
    kill_at_ = blocked ? 0 : now + ms(4000);
}

Health OwnerProcess::report(Health health) {
    if (std::strcmp(state_, health.state) != 0) {
        log_("Carina lifecycle %s pid=%d epoch=%llu", health.state, static_cast<int>(pid_),
             static_cast<unsigned long long>(epoch_));
        state_ = health.state;
    }
    return health;
}

Health OwnerProcess::tick(uint64_t now, bool predict, bool manual_reset) {
    imu_ = {};
    if (pid_ > 0 && reap()) backoff(now);
    if (pid_ < 0) {
        if (now >= retry_at_ && (!observe_ || !attempted_)) launch(now);
        return report({false, false, pid_ > 0 ? "starting" : "waiting_for_device"});
    }
    if (stopping_) {
        if (kill_at_ && now >= kill_at_) {
            log_("Carina owner teardown deadline pid=%d: SIGKILL", static_cast<int>(pid_));
            kill(pid_, SIGKILL);
            kill_at_ = 0;
        }
        return report({false, false, "replacing_owner"});
    }

    for (int n = 0; n < 32; ++n) {
        Snapshot next;
        if (recv(fd_, &next, sizeof(next), MSG_TRUNC) != sizeof(next)) break;
        if (next.epoch != epoch_ || next.done_ns <= sample_.done_ns) continue;
        const auto received = now_ns();
        if (!fresh(received, next.done_ns, pose_max_age)) continue;
        // A short SDK loss can re-anchor the world even if a second packet already says stable.
        // Feed each sample into the stability gate before retaining the latest pose.
        health_.update(next, received);
        totals_.imu_count += next.imu_count - previous_counts_.imu_count;
        totals_.stereo_count += next.stereo_count - previous_counts_.stereo_count;
        totals_.rgb_count += next.rgb_count - previous_counts_.rgb_count;
        totals_.rgb_sent += next.rgb_sent - previous_counts_.rgb_sent;
        previous_counts_ = next;
        display_ready_ = true;
        sample_ = next;
        accumulate(imu_, next.imu);
    }
    now = now_ns();
    auto health = health_.update(sample_, now);
    if (health.sustained) failures_ = 0;
    report(health);
    if (!observe_ && (health.action != Recovery::none || (manual_reset && sample_.done_ns))) {
        // Transport failures take priority over a manual pose reset.
        if (health.action == Recovery::none) {
            request(Recovery::reset, "manual_reset", now, predict);
        } else {
            request(health.action, health.state, now, predict);
        }
        return report({false, false, stopping_ ? "replacing_owner" : "recovering"});
    }
    if (predict != predict_) {
        const Command cmd{epoch_, Action::poll, predict};
        if (send(fd_, &cmd, sizeof(cmd), 0) == sizeof(cmd)) predict_ = predict;
    }
    return health;
}

void OwnerProcess::stop() {
    if (pid_ <= 0 || reap()) return;
    if (!stopping_) kill(pid_, SIGTERM);
    auto deadline = std::chrono::steady_clock::now() +
                    std::chrono::milliseconds(stopping_ && !kill_at_ ? 0 : 4000);
    while (std::chrono::steady_clock::now() < deadline) {
        if (reap()) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
    log_("Carina owner shutdown deadline pid=%d: SIGKILL", static_cast<int>(pid_));
    kill(pid_, SIGKILL);
    // A task stuck inside the kernel can be temporarily unkillable. Never wait synchronously.
    deadline = std::chrono::steady_clock::now() + std::chrono::milliseconds(250);
    while (std::chrono::steady_clock::now() < deadline) {
        if (reap()) return;
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    close(fd_);
    fd_ = -1;
}

}  // namespace carina
