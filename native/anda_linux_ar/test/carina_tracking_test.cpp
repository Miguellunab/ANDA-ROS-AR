#include "../src/carina_tracking.hpp"

#include <cassert>

using namespace std::chrono_literals;
using namespace carina_tracking;

int main() {
    // The five failing startup traces each began with stereo stamps about
    // 20.8 s ahead, then went backward while frames kept arriving at 25 Hz.
    const uint64_t imu = 10'100'000'000;
    SensorArrival arrivals{imu, 10'000'000'000};
    assert(arrivals.live(imu));
    arrivals.stereo_ns = 10'120'000'000;
    assert(arrivals.live(10'130'000'000));
    assert(!arrivals.live(10'250'000'001)); // stale IMU
    arrivals.imu_ns = 10'421'000'000;
    assert(!arrivals.live(10'421'000'000)); // stale stereo
    assert(!SensorArrival{}.live(imu));

    assert(acquiring(3499ms, false, false));
    assert(!acquiring(3500ms, false, false));
    assert(acquiring(11999ms, false, true));
    assert(!acquiring(12000ms, false, true));
    assert(!acquiring(5s, true, true));
    assert(!first_loss_needs_reset(4999ms, true));
    assert(first_loss_needs_reset(5s, true));
    assert(first_loss_needs_reset(1s, false));

    const auto t0 = Clock::time_point{} + 10s;
    DivergenceHold hold;
    hold.update(t0, true, true);
    assert(hold.active());
    assert(!hold.needs_reset(t0, true));
    assert(hold.needs_reset(t0, false));
    for (auto elapsed = 10ms; elapsed < 460ms; elapsed += 10ms) {
        hold.update(t0 + elapsed, false, true);
        assert(hold.active());
    }
    hold.update(t0 + 460ms, false, true);
    assert(!hold.active());

    hold.update(t0 + 2s, true, true);
    hold.update(t0 + 2100ms, false, true);
    hold.update(t0 + 2600ms, false, true); // pose polling was blocked
    assert(hold.active());
    hold.update(t0 + 3950ms, false, false);
    assert(hold.active());
    assert(!hold.needs_reset(t0 + 3999ms, true));
    assert(hold.needs_reset(t0 + 4s, true));
    hold.clear();
    assert(!hold.needs_reset(t0 + 4s, false));

    DivergenceGuard guard;
    float pose[7] = {0, 0, 0, 1, 0, 0, 0};
    assert(!guard.update(0.0, pose, 0.0, 0.0).reason);
    pose[0] = 0.15f;
    assert(guard.update(0.016, pose, 0.0, 0.0).reason);
    guard.clear();
    assert(!guard.update(0.020, pose, 0.0, 0.0).reason);

    // Quietud: reposo -> cuenta; pasos (|a| oscilando) o giro -> 0
    Stillness still;
    double q = 0.0;
    for (int k = 0; k <= 30; ++k) q = still.update(k / 60.0, 9.81 + 0.02 * ((k % 2) ? 1 : -1), 0.05);
    assert(q == 0.0);  // ventana aun no llena (0.5 s)
    for (int k = 31; k <= 180; ++k) q = still.update(k / 60.0, 9.81, 0.05);
    assert(q > 1.0);
    for (int k = 181; k <= 240; ++k) q = still.update(k / 60.0, 9.81 + ((k / 8) % 2 ? 1.5 : -1.5), 0.2);
    assert(q == 0.0);
    Stillness turn;
    for (int k = 0; k <= 120; ++k) q = turn.update(k / 60.0, 9.81, 0.8);
    assert(q == 0.0);
}
