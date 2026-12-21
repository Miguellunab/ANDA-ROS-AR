// Replay monotonic sensor evidence through exactly the same policy as the supervisor.
#include "../src/carina_health.hpp"

#include <iostream>
#include <string>

int main(int argc, char** argv) {
    const bool require_vio = argc > 1 && std::string(argv[1]) == "vio";
    const bool after_l2 = argc > 2 && std::string(argv[2]) == "recreated";
    carina::TrackingHealth health(require_vio);
    carina::Snapshot sample;
    uint64_t t0 = 0;
    bool was_usable = false;
    bool first = true;
    while (std::cin >> sample.done_ns >> sample.rc >> sample.status
           >> sample.imu_ns >> sample.stereo_ns >> sample.vio_ns
           >> sample.pose[0] >> sample.pose[1] >> sample.pose[2]
           >> sample.pose[3] >> sample.pose[4] >> sample.pose[5] >> sample.pose[6]) {
        if (first) {
            first = false;
            t0 = sample.done_ns;
            health.begin(after_l2 ? carina::Action::recreate : carina::Action::poll, t0);
        }
        sample.pose_ns = sample.imu_ns;
        const auto state = health.update(sample, sample.done_ns);
        const auto elapsed = (sample.done_ns - t0) * 1e-9;
        if (state.usable != was_usable) {
            std::cout << (state.usable ? "lock" : "loss") << ' ' << elapsed << '\n';
            was_usable = state.usable;
        }
        if (state.action != carina::Recovery::none) {
            std::cout << "action " << elapsed << ' ' << static_cast<int>(state.action) << ' ' << state.state << '\n';
            break;  // The recording did not execute this counterfactual action.
        }
    }
}
