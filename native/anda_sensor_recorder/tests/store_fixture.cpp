#include "../store.hpp"

using namespace anda;
using namespace std::chrono;

int main(int argc, char** argv) {
    if (argc != 3) return 2;
    const std::string mode(argv[2]);
    const bool live = mode == "live";
    const bool load = mode == "load" || live;
    Store store(argv[1], true, load ? 32 << 20 : 64, live);
    const uint64_t start = 10'000'000'000;
    const uint64_t framePeriod = 40'000'000;
    const int frames = load ? 75 : 2;
    store.put("source", "test_fixture");
    store.put("start_host_ns", std::to_string(start));
    store.put("end_host_ns", std::to_string(start + frames * framePeriod));
    store.put("prediction_ms", "12");
    store.put("rgb_source_gaps", "0");
    store.arm(start);

    const auto epoch = steady_clock::now();
    std::thread motion([&] {
        const float samples[] = {0.25f, -9.5f, 1.0f, -0.75f, 0.25f, 0.125f, 0.0f};
        const int perFrame = load ? 20 : 2;
        for (int i = 0; i < frames * perFrame; ++i) {
            const auto offset = i * framePeriod / perFrame;
            const auto t = start + offset;
            if (load) std::this_thread::sleep_until(epoch + nanoseconds(offset));
            Event imu(Imu, t);
            imu.sdkTime = t / 1e9;
            store.capture(imu, true, {{{samples, 24}}});
            if (i % perFrame == 0) {
                Event vio(Vio, t);
                vio.sdkTime = t / 1e9;
                store.capture(vio, true, {{{samples, 28}}});
                Event current(Current, t);
                current.result = 0;
                current.status = 0;
                current.queryEndNs = t + 1;
                store.capture(current, true, {{{samples, 28}}});
                Event predicted = current;
                predicted.stream = Predicted;
                predicted.hostNs += 2;
                predicted.queryEndNs = t + 3;
                store.capture(predicted, true, {{{samples, 28}}});
                if (!load && i == 0) {
                    predicted.result = -1;
                    predicted.status.reset();
                    store.capture(predicted, true);
                }
            }
        }
    });

    const int w = load ? 640 : 2, h = load ? 480 : 2;
    const size_t planeSize = w * h;
    std::array<std::vector<uint8_t>, 4> gray;
    for (size_t i = 0; i < gray.size(); ++i) gray[i].assign(planeSize, 50 + i);
    std::vector<uint8_t> jpeg(load ? 200'000 : 4, 0x5a);
    jpeg[0] = 0xff;
    jpeg[1] = 0xd8;
    jpeg[jpeg.size() - 2] = 0xff;
    jpeg.back() = 0xd9;

    for (int i = 0; i < frames; ++i) {
        const auto offset = i * framePeriod;
        auto t = start + offset;
        if (load) std::this_thread::sleep_until(epoch + nanoseconds(offset));
        Event rgb(RGB, t++);
        rgb.width = 1920;
        rgb.height = 1080;
        rgb.sdkNs = t;
        rgb.sdkSequence = i;
        store.capture(rgb, true, {{{jpeg.data(), jpeg.size()}}});
        Event stereo(Stereo, t);
        stereo.width = w;
        stereo.height = h;
        stereo.sdkTime = t / 1e9;
        stereo.mask = load || i == 0 ? 15 : 7;
        std::array<Bytes, 4> planes{};
        for (size_t bit = 0; bit < planes.size(); ++bit) {
            if (*stereo.mask & (1 << bit)) planes[bit] = {gray[bit].data(), planeSize};
        }
        store.capture(stereo, true, planes);
    }
    motion.join();
    if (!load) {
        uint8_t oversized[65]{};
        store.capture(Event(RGB, start), true, {{{oversized, sizeof(oversized)}}});
        store.capture(Event(Imu, start), false);
    }
    if (mode == "unfinished") {
        store.drain();
        return store.failed();
    }
    return store.finish("complete") ? 0 : 1;
}
