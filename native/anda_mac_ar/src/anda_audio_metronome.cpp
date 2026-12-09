#include <AudioToolbox/AudioToolbox.h>
#include <CoreAudio/CoreAudio.h>
#include <CoreFoundation/CoreFoundation.h>
#include <mach/mach_time.h>
#include <pthread.h>
#include <time.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

namespace {

static mach_timebase_info_data_t g_timebase = {0, 0};

inline void ensure_timebase() {
    if (g_timebase.denom == 0) {
        mach_timebase_info(&g_timebase);
    }
}

inline int64_t uptime_now_ns() {
    return static_cast<int64_t>(clock_gettime_nsec_np(CLOCK_UPTIME_RAW));
}

inline int64_t host_time_to_ns(uint64_t host_time) {
    ensure_timebase();
    __uint128_t num = static_cast<__uint128_t>(host_time) * static_cast<__uint128_t>(g_timebase.numer);
    return static_cast<int64_t>(num / static_cast<__uint128_t>(g_timebase.denom));
}

inline uint64_t ns_to_host_time(int64_t ns) {
    ensure_timebase();
    if (ns <= 0) return 0;
    __uint128_t num = static_cast<__uint128_t>(ns) * static_cast<__uint128_t>(g_timebase.denom);
    return static_cast<uint64_t>(num / static_cast<__uint128_t>(g_timebase.numer));
}

std::string json_escape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (unsigned char c : s) {
        switch (c) {
            case '"': out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\b': out += "\\b"; break;
            case '\f': out += "\\f"; break;
            case '\n': out += "\\n"; break;
            case '\r': out += "\\r"; break;
            case '\t': out += "\\t"; break;
            default:
                if (c < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x", c);
                    out += buf;
                } else {
                    out += static_cast<char>(c);
                }
        }
    }
    return out;
}

std::string to_lower_ascii(std::string s) {
    for (char& ch : s) {
        if (ch >= 'A' && ch <= 'Z') ch = static_cast<char>(ch - 'A' + 'a');
    }
    return s;
}

std::vector<std::string> split_csv(const std::string& csv) {
    std::vector<std::string> res;
    std::stringstream ss(csv);
    std::string item;
    while (std::getline(ss, item, ',')) {
        size_t a = 0;
        while (a < item.size() && (item[a] == ' ' || item[a] == '\t')) ++a;
        size_t b = item.size();
        while (b > a && (item[b - 1] == ' ' || item[b - 1] == '\t')) --b;
        if (b > a) res.push_back(to_lower_ascii(item.substr(a, b - a)));
    }
    return res;
}

std::string cfstring_to_std(CFStringRef cf) {
    if (!cf) return "";
    CFIndex len = CFStringGetLength(cf);
    CFIndex max_sz = CFStringGetMaximumSizeForEncoding(len, kCFStringEncodingUTF8) + 1;
    std::string buf(static_cast<size_t>(max_sz), '\0');
    if (CFStringGetCString(cf, buf.data(), max_sz, kCFStringEncodingUTF8)) {
        buf.resize(std::strlen(buf.c_str()));
        return buf;
    }
    return "";
}

std::string transport_to_string(UInt32 t) {
    switch (t) {
        case kAudioDeviceTransportTypeBuiltIn: return "BuiltIn";
        case kAudioDeviceTransportTypeUSB: return "USB";
        case kAudioDeviceTransportTypeDisplayPort: return "DisplayPort";
        case kAudioDeviceTransportTypeHDMI: return "HDMI";
        case kAudioDeviceTransportTypeBluetooth: return "Bluetooth";
        case kAudioDeviceTransportTypeBluetoothLE: return "BluetoothLE";
        case kAudioDeviceTransportTypeAirPlay: return "AirPlay";
        case kAudioDeviceTransportTypeVirtual: return "Virtual";
        case kAudioDeviceTransportTypeAggregate: return "Aggregate";
        case kAudioDeviceTransportTypeThunderbolt: return "Thunderbolt";
        case kAudioDeviceTransportTypePCI: return "PCI";
        case kAudioDeviceTransportTypeFireWire: return "FireWire";
        default: {
            char fourcc[5] = {
                static_cast<char>((t >> 24) & 0xFF),
                static_cast<char>((t >> 16) & 0xFF),
                static_cast<char>((t >> 8) & 0xFF),
                static_cast<char>(t & 0xFF),
                '\0'
            };
            for (int i = 0; i < 4; ++i) {
                if (fourcc[i] < 32 || fourcc[i] > 126) {
                    char hex[16];
                    std::snprintf(hex, sizeof(hex), "0x%08x", static_cast<unsigned>(t));
                    return hex;
                }
            }
            return std::string(fourcc);
        }
    }
}

struct AudioDeviceInfo {
    AudioDeviceID id = kAudioObjectUnknown;
    std::string name;
    std::string manufacturer;
    std::string uid;
    std::string transport;
    double sample_rate = 48000.0;
    int output_channels = 0;
    bool is_default_output = false;
    bool matches_viture = false;
};

std::string get_device_string_prop(AudioDeviceID dev, AudioObjectPropertySelector sel) {
    AudioObjectPropertyAddress addr{sel, kAudioObjectPropertyScopeGlobal, kAudioObjectPropertyElementMain};
    CFStringRef cf = nullptr;
    UInt32 sz = sizeof(cf);
    if (AudioObjectGetPropertyData(dev, &addr, 0, nullptr, &sz, &cf) == noErr && cf != nullptr) {
        std::string s = cfstring_to_std(cf);
        CFRelease(cf);
        return s;
    }
    return "";
}

int get_device_output_channels(AudioDeviceID dev) {
    AudioObjectPropertyAddress addr{
        kAudioDevicePropertyStreamConfiguration,
        kAudioDevicePropertyScopeOutput,
        kAudioObjectPropertyElementMain
    };
    UInt32 sz = 0;
    if (AudioObjectGetPropertyDataSize(dev, &addr, 0, nullptr, &sz) != noErr || sz == 0) {
        return 0;
    }
    std::vector<uint8_t> buf(sz);
    auto* list = reinterpret_cast<AudioBufferList*>(buf.data());
    if (AudioObjectGetPropertyData(dev, &addr, 0, nullptr, &sz, list) != noErr) {
        return 0;
    }
    int total = 0;
    for (UInt32 i = 0; i < list->mNumberBuffers; ++i) {
        total += static_cast<int>(list->mBuffers[i].mNumberChannels);
    }
    return total;
}

double get_device_sample_rate(AudioDeviceID dev) {
    AudioObjectPropertyAddress addr{
        kAudioDevicePropertyNominalSampleRate,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    Float64 sr = 48000.0;
    UInt32 sz = sizeof(sr);
    if (AudioObjectGetPropertyData(dev, &addr, 0, nullptr, &sz, &sr) == noErr && sr > 1000.0) {
        return static_cast<double>(sr);
    }
    return 48000.0;
}

UInt32 get_device_transport(AudioDeviceID dev) {
    AudioObjectPropertyAddress addr{
        kAudioDevicePropertyTransportType,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 tr = 0;
    UInt32 sz = sizeof(tr);
    if (AudioObjectGetPropertyData(dev, &addr, 0, nullptr, &sz, &tr) == noErr) {
        return tr;
    }
    return 0;
}

AudioDeviceID get_default_output_device_id() {
    AudioObjectPropertyAddress addr{
        kAudioHardwarePropertyDefaultOutputDevice,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    AudioDeviceID dev = kAudioObjectUnknown;
    UInt32 sz = sizeof(dev);
    if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &addr, 0, nullptr, &sz, &dev) == noErr) {
        return dev;
    }
    return kAudioObjectUnknown;
}

uint32_t get_device_output_latency_frames(AudioDeviceID dev) {
    uint32_t total = 0;
    {
        AudioObjectPropertyAddress addr{
            kAudioDevicePropertyLatency,
            kAudioDevicePropertyScopeOutput,
            kAudioObjectPropertyElementMain
        };
        UInt32 v = 0, sz = sizeof(v);
        if (AudioObjectGetPropertyData(dev, &addr, 0, nullptr, &sz, &v) == noErr) total += v;
    }
    {
        AudioObjectPropertyAddress addr{
            kAudioDevicePropertySafetyOffset,
            kAudioDevicePropertyScopeOutput,
            kAudioObjectPropertyElementMain
        };
        UInt32 v = 0, sz = sizeof(v);
        if (AudioObjectGetPropertyData(dev, &addr, 0, nullptr, &sz, &v) == noErr) total += v;
    }
    {
        AudioObjectPropertyAddress addr{
            kAudioDevicePropertyStreams,
            kAudioDevicePropertyScopeOutput,
            kAudioObjectPropertyElementMain
        };
        UInt32 sz = 0;
        if (AudioObjectGetPropertyDataSize(dev, &addr, 0, nullptr, &sz) == noErr && sz >= sizeof(AudioStreamID)) {
            std::vector<AudioStreamID> streams(sz / sizeof(AudioStreamID));
            if (AudioObjectGetPropertyData(dev, &addr, 0, nullptr, &sz, streams.data()) == noErr && !streams.empty()) {
                AudioObjectPropertyAddress s_addr{
                    kAudioStreamPropertyLatency,
                    kAudioObjectPropertyScopeGlobal,
                    kAudioObjectPropertyElementMain
                };
                UInt32 sl = 0, sl_sz = sizeof(sl);
                if (AudioObjectGetPropertyData(streams[0], &s_addr, 0, nullptr, &sl_sz, &sl) == noErr) {
                    total += sl;
                }
            }
        }
    }
    return total;
}

bool device_matches_keywords(const AudioDeviceInfo& d, const std::vector<std::string>& keywords) {
    std::string hay = to_lower_ascii(d.name + " " + d.manufacturer + " " + d.uid);
    for (const auto& kw : keywords) {
        if (!kw.empty() && hay.find(kw) != std::string::npos) {
            return true;
        }
    }
    return false;
}

std::vector<AudioDeviceInfo> enumerate_output_devices(const std::vector<std::string>& keywords, AudioDeviceID* out_default_id) {
    AudioDeviceID def_id = get_default_output_device_id();
    if (out_default_id) *out_default_id = def_id;

    AudioObjectPropertyAddress addr{
        kAudioHardwarePropertyDevices,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 sz = 0;
    std::vector<AudioDeviceInfo> out;
    if (AudioObjectGetPropertyDataSize(kAudioObjectSystemObject, &addr, 0, nullptr, &sz) != noErr || sz == 0) {
        return out;
    }
    std::vector<AudioDeviceID> ids(sz / sizeof(AudioDeviceID));
    if (AudioObjectGetPropertyData(kAudioObjectSystemObject, &addr, 0, nullptr, &sz, ids.data()) != noErr) {
        return out;
    }
    for (AudioDeviceID id : ids) {
        int ch = get_device_output_channels(id);
        if (ch <= 0) continue;
        AudioDeviceInfo info;
        info.id = id;
        info.name = get_device_string_prop(id, kAudioObjectPropertyName);
        info.manufacturer = get_device_string_prop(id, kAudioObjectPropertyManufacturer);
        info.uid = get_device_string_prop(id, kAudioDevicePropertyDeviceUID);
        info.transport = transport_to_string(get_device_transport(id));
        info.sample_rate = get_device_sample_rate(id);
        info.output_channels = ch;
        info.is_default_output = (id == def_id);
        info.matches_viture = device_matches_keywords(info, keywords);
        out.push_back(std::move(info));
    }
    return out;
}

const AudioDeviceInfo* select_device_from_list(
    const std::vector<AudioDeviceInfo>& devs,
    const std::string& policy,
    AudioDeviceID default_id,
    std::string* selection_reason
) {
    if (devs.empty()) {
        if (selection_reason) *selection_reason = "no_output_devices";
        return nullptr;
    }
    std::string p_low = to_lower_ascii(policy);
    if (p_low.empty() || p_low == "auto") {
        for (const auto& d : devs) {
            if (d.matches_viture) {
                if (selection_reason) *selection_reason = "matched_viture_auto";
                return &d;
            }
        }
        for (const auto& d : devs) {
            if (d.id == default_id || d.is_default_output) {
                if (selection_reason) *selection_reason = "fallback_system_default";
                return &d;
            }
        }
        if (selection_reason) *selection_reason = "fallback_first_device";
        return &devs[0];
    }
    if (p_low == "default") {
        for (const auto& d : devs) {
            if (d.id == default_id || d.is_default_output) {
                if (selection_reason) *selection_reason = "explicit_default";
                return &d;
            }
        }
        if (selection_reason) *selection_reason = "fallback_first_device";
        return &devs[0];
    }
    // Exact UID match first
    for (const auto& d : devs) {
        if (d.uid == policy) {
            if (selection_reason) *selection_reason = "matched_uid";
            return &d;
        }
    }
    // Case-insensitive substring on name, manufacturer or uid
    for (const auto& d : devs) {
        std::string hay = to_lower_ascii(d.name + " " + d.manufacturer + " " + d.uid);
        if (hay.find(p_low) != std::string::npos) {
            if (selection_reason) *selection_reason = "matched_query";
            return &d;
        }
    }
    for (const auto& d : devs) {
        if (d.id == default_id || d.is_default_output) {
            if (selection_reason) *selection_reason = "query_not_found_fallback_default";
            return &d;
        }
    }
    if (selection_reason) *selection_reason = "query_not_found_fallback_first";
    return &devs[0];
}

// Lock-free SPSC ring buffer (capacity must be power of 2)
template <typename T, size_t Capacity>
class SpscRing {
    static_assert((Capacity & (Capacity - 1)) == 0, "Capacity must be power of 2");
public:
    bool push(const T& item) {
        const size_t w = write_idx_.load(std::memory_order_relaxed);
        const size_t r = read_idx_.load(std::memory_order_acquire);
        if (w - r >= Capacity) {
            return false;
        }
        buf_[w & (Capacity - 1)] = item;
        write_idx_.store(w + 1, std::memory_order_release);
        return true;
    }

    size_t push_bulk(const T* items, size_t count) {
        const size_t w = write_idx_.load(std::memory_order_relaxed);
        const size_t r = read_idx_.load(std::memory_order_acquire);
        const size_t avail = Capacity - (w - r);
        const size_t n = std::min(count, avail);
        for (size_t i = 0; i < n; ++i) {
            buf_[(w + i) & (Capacity - 1)] = items[i];
        }
        write_idx_.store(w + n, std::memory_order_release);
        return n;
    }

    bool pop(T& out) {
        const size_t r = read_idx_.load(std::memory_order_relaxed);
        const size_t w = write_idx_.load(std::memory_order_acquire);
        if (r == w) return false;
        out = buf_[r & (Capacity - 1)];
        read_idx_.store(r + 1, std::memory_order_release);
        return true;
    }

    size_t pop_bulk(T* out, size_t max_count) {
        const size_t r = read_idx_.load(std::memory_order_relaxed);
        const size_t w = write_idx_.load(std::memory_order_acquire);
        const size_t avail = w - r;
        const size_t n = std::min(max_count, avail);
        for (size_t i = 0; i < n; ++i) {
            out[i] = buf_[(r + i) & (Capacity - 1)];
        }
        read_idx_.store(r + n, std::memory_order_release);
        return n;
    }

    void clear() {
        const size_t w = write_idx_.load(std::memory_order_acquire);
        read_idx_.store(w, std::memory_order_release);
    }

private:
    std::vector<T> buf_ = std::vector<T>(Capacity);
    std::atomic<size_t> write_idx_{0};
    std::atomic<size_t> read_idx_{0};
};

struct BeatRecord {
    uint64_t beat_index = 0;
    uint64_t segment_beat_idx = 0;
    double bpm = 100.0;
    double volume = 0.7;
    int64_t scheduled_mono_ns = 0;
    int64_t render_callback_mono_ns = 0;
    int64_t host_time_mono_ns = 0;
    int64_t actual_output_mono_ns = 0;
    double timing_error_ms = 0.0;
    uint64_t target_sample = 0;
    int32_t offset_frames = 0;
};

struct ActiveVoice {
    bool active = false;
    size_t pos = 0;
};

struct WavHeader {
    char riff[4] = {'R', 'I', 'F', 'F'};
    uint32_t chunk_size = 36;
    char wave[4] = {'W', 'A', 'V', 'E'};
    char fmt[4] = {'f', 'm', 't', ' '};
    uint32_t subchunk1_size = 16;
    uint16_t audio_format = 1; // PCM
    uint16_t num_channels = 1;
    uint32_t sample_rate = 48000;
    uint32_t byte_rate = 96000;
    uint16_t block_align = 2;
    uint16_t bits_per_sample = 16;
    char data[4] = {'d', 'a', 't', 'a'};
    uint32_t data_size = 0;
};

struct MetronomeEngine {
    double sample_rate = 48000.0;
    uint32_t output_latency_frames = 0;
    std::vector<float> click_waveform;

    // Control targets written by command thread, read by RT thread
    std::atomic<bool> target_enabled{false};
    std::atomic<double> target_bpm{100.0};
    std::atomic<double> target_volume{0.7};

    // Recording control
    std::atomic<bool> rec_wanted{false};
    std::atomic<bool> rec_started_reported{false};
    std::atomic<int64_t> rec_audio_start_mono_ns{0};
    std::atomic<int64_t> rec_render_start_mono_ns{0};
    std::atomic<int64_t> rec_last_sample_end_mono_ns{0};
    std::atomic<uint64_t> rec_ring_dropped{0};

    // RT state (owned strictly by RT thread)
    bool rt_enabled = false;
    double rt_bpm = 100.0;
    double rt_gain_cur = 0.0;
    double rt_target_vol = 0.7;
    uint64_t total_samples_rendered = 0;
    uint64_t global_beat_counter = 0;
    uint64_t segment_origin_sample = 0;
    int64_t segment_origin_mono_ns = 0;
    uint64_t segment_beat_idx = 0;
    uint64_t last_beat_sample = 0;
    int64_t last_beat_scheduled_ns = 0;
    bool has_emitted_in_segment = false;
    uint64_t next_beat_sample = 0;
    int64_t next_beat_scheduled_ns = 0;
    ActiveVoice voices[4];

    // Lock-free queues RT -> non-RT
    SpscRing<BeatRecord, 2048> beat_ring;
    SpscRing<int16_t, 524288> pcm_ring;

    // Scratch buffer owned by RT thread (preallocated)
    std::vector<int16_t> rt_pcm_scratch = std::vector<int16_t>(8192);

    // Output mutex for stdout JSON
    std::mutex stdout_mtx;

    // Recording file state (owned by wav writer / command thread)
    std::mutex rec_mtx;
    std::string rec_wav_path;
    std::ofstream rec_fp;
    uint64_t rec_samples_written = 0;
    bool rec_file_open = false;

    std::atomic<bool> quit_requested{false};

    void build_click(double freq_hz, double duration_ms) {
        double sr = std::max(8000.0, sample_rate);
        double dur_s = std::clamp(duration_ms, 8.0, 120.0) * 1e-3;
        size_t n = std::max<size_t>(64, static_cast<size_t>(std::llround(dur_s * sr)));
        click_waveform.assign(n, 0.0f);

        const double f1 = std::clamp(freq_hz, 200.0, 6000.0);
        const double f2 = f1 * 2.0;
        const double f3 = f1 * 2.9966555; // ~3136 Hz when f1=1046.5 Hz
        const double tau1 = 0.0090;
        const double tau2 = 0.0050;
        const double tau3 = 0.0025;
        const double attack_s = 0.0015;
        const double release_s = 0.0020;
        const double two_pi = 2.0 * M_PI;

        double max_abs = 0.0;
        for (size_t i = 0; i < n; ++i) {
            double t = static_cast<double>(i) / sr;
            double env = 1.0;
            if (t < attack_s) {
                env *= 0.5 * (1.0 - std::cos(M_PI * (t / attack_s)));
            }
            double rem = dur_s - t;
            if (rem < release_s) {
                double u = std::max(0.0, rem / release_s);
                env *= 0.5 * (1.0 - std::cos(M_PI * u));
            }
            double s =
                1.00 * std::exp(-t / tau1) * std::sin(two_pi * f1 * t) +
                0.35 * std::exp(-t / tau2) * std::sin(two_pi * f2 * t) +
                0.18 * std::exp(-t / tau3) * std::sin(two_pi * f3 * t);
            double v = s * env;
            click_waveform[i] = static_cast<float>(v);
            max_abs = std::max(max_abs, std::abs(v));
        }
        if (max_abs > 1e-9) {
            float scale = static_cast<float>(0.85 / max_abs);
            for (float& x : click_waveform) {
                x *= scale;
            }
        }
        if (!click_waveform.empty()) {
            click_waveform.back() = 0.0f;
        }
    }

    inline int64_t sample_to_output_ns(uint64_t sample_idx, uint64_t buf_s0, int64_t host_ns) const {
        int64_t rel_frames = static_cast<int64_t>(sample_idx) - static_cast<int64_t>(buf_s0);
        double dt_ns = (static_cast<double>(rel_frames) + static_cast<double>(output_latency_frames)) * 1.0e9 / sample_rate;
        return host_ns + static_cast<int64_t>(std::llround(dt_ns));
    }

    void trigger_voice() {
        size_t best_slot = 0;
        size_t max_pos = 0;
        for (size_t i = 0; i < 4; ++i) {
            if (!voices[i].active) {
                voices[i].active = true;
                voices[i].pos = 0;
                return;
            }
            if (voices[i].pos >= max_pos) {
                max_pos = voices[i].pos;
                best_slot = i;
            }
        }
        voices[best_slot].active = true;
        voices[best_slot].pos = 0;
    }

    void schedule_next_from_origin(uint64_t k) {
        double spb = sample_rate * 60.0 / rt_bpm;
        double nspb = 60.0e9 / rt_bpm;
        segment_beat_idx = k;
        next_beat_sample = segment_origin_sample + static_cast<uint64_t>(std::llround(static_cast<double>(k) * spb));
        next_beat_scheduled_ns = segment_origin_mono_ns + static_cast<int64_t>(std::llround(static_cast<double>(k) * nspb));
    }

    // Strictly lock-free, no malloc, no syscalls (except clock_gettime_nsec_np)
    void render_frames(
        float* mono_out,
        uint32_t n_frames,
        int64_t host_time_ns,
        int64_t render_cb_ns
    ) {
        const uint64_t s0 = total_samples_rendered;
        const uint64_t s1 = s0 + n_frames;

        const bool want_en = target_enabled.load(std::memory_order_acquire);
        const double want_bpm = std::clamp(target_bpm.load(std::memory_order_acquire), 30.0, 240.0);
        const double want_vol = std::clamp(target_volume.load(std::memory_order_acquire), 0.0, 1.0);
        rt_target_vol = want_vol;

        if (want_en && !rt_enabled) {
            rt_enabled = true;
            rt_bpm = want_bpm;
            segment_origin_sample = s0;
            segment_origin_mono_ns = sample_to_output_ns(s0, s0, host_time_ns);
            has_emitted_in_segment = false;
            schedule_next_from_origin(0);
        } else if (!want_en && rt_enabled) {
            rt_enabled = false;
            has_emitted_in_segment = false;
        } else if (rt_enabled && std::abs(want_bpm - rt_bpm) > 1e-4) {
            rt_bpm = want_bpm;
            if (has_emitted_in_segment) {
                segment_origin_sample = last_beat_sample;
                segment_origin_mono_ns = last_beat_scheduled_ns;
                schedule_next_from_origin(1);
                if (next_beat_sample < s0) {
                    segment_origin_sample = s0;
                    segment_origin_mono_ns = sample_to_output_ns(s0, s0, host_time_ns);
                    schedule_next_from_origin(0);
                }
            } else {
                segment_origin_sample = s0;
                segment_origin_mono_ns = sample_to_output_ns(s0, s0, host_time_ns);
                schedule_next_from_origin(0);
            }
        }

        const double target_gain = (want_vol <= 1e-6) ? 0.0 : std::pow(want_vol, 1.5);
        const double ramp_step = 1.0 / std::max(1.0, sample_rate * 0.005); // ~5ms smooth ramp
        const size_t click_len = click_waveform.size();
        const bool rec_on = rec_wanted.load(std::memory_order_acquire);

        if (rec_on && !rec_started_reported.load(std::memory_order_relaxed)) {
            rec_audio_start_mono_ns.store(sample_to_output_ns(s0, s0, host_time_ns), std::memory_order_relaxed);
            rec_render_start_mono_ns.store(render_cb_ns, std::memory_order_relaxed);
            rec_started_reported.store(true, std::memory_order_release);
        }

        const bool capture_pcm = rec_on && n_frames <= rt_pcm_scratch.size();
        for (uint32_t i = 0; i < n_frames; ++i) {
            const uint64_t cur_sample = s0 + i;

            // Trigger beats scheduled at cur_sample
            while (rt_enabled && cur_sample >= next_beat_sample && next_beat_sample < s1) {
                trigger_voice();
                ++global_beat_counter;
                last_beat_sample = next_beat_sample;
                last_beat_scheduled_ns = next_beat_scheduled_ns;
                has_emitted_in_segment = true;

                int64_t act_ns = sample_to_output_ns(next_beat_sample, s0, host_time_ns);
                BeatRecord rec;
                rec.beat_index = global_beat_counter;
                rec.segment_beat_idx = segment_beat_idx;
                rec.bpm = rt_bpm;
                rec.volume = rt_target_vol;
                rec.scheduled_mono_ns = next_beat_scheduled_ns;
                rec.render_callback_mono_ns = render_cb_ns;
                rec.host_time_mono_ns = host_time_ns;
                rec.actual_output_mono_ns = act_ns;
                rec.timing_error_ms = static_cast<double>(act_ns - next_beat_scheduled_ns) * 1e-6;
                rec.target_sample = next_beat_sample;
                rec.offset_frames = static_cast<int32_t>(static_cast<int64_t>(next_beat_sample) - static_cast<int64_t>(s0));
                beat_ring.push(rec);

                schedule_next_from_origin(segment_beat_idx + 1);
            }

            // Smooth gain ramp
            if (rt_gain_cur < target_gain) {
                rt_gain_cur = std::min(target_gain, rt_gain_cur + ramp_step);
            } else if (rt_gain_cur > target_gain) {
                rt_gain_cur = std::max(target_gain, rt_gain_cur - ramp_step);
            }

            double mix = 0.0;
            for (size_t v = 0; v < 4; ++v) {
                if (voices[v].active) {
                    size_t p = voices[v].pos++;
                    if (p < click_len) {
                        mix += static_cast<double>(click_waveform[p]);
                    } else {
                        voices[v].active = false;
                    }
                }
            }

            double sample_d = mix * rt_gain_cur;
            if (sample_d > 1.0) sample_d = 1.0;
            else if (sample_d < -1.0) sample_d = -1.0;
            float sample_f = static_cast<float>(sample_d);
            mono_out[i] = sample_f;

            if (capture_pcm) {
                long q = std::lround(sample_d * 32767.0);
                if (q > 32767) q = 32767;
                else if (q < -32768) q = -32768;
                rt_pcm_scratch[i] = static_cast<int16_t>(q);
            }
        }

        if (capture_pcm) {
            size_t pushed = pcm_ring.push_bulk(rt_pcm_scratch.data(), n_frames);
            if (pushed < n_frames) {
                rec_ring_dropped.fetch_add(n_frames - pushed, std::memory_order_relaxed);
            }
            rec_last_sample_end_mono_ns.store(sample_to_output_ns(s1, s0, host_time_ns), std::memory_order_relaxed);
        } else if (rec_on) {
            // Fallback frame-by-frame if n_frames exceeded scratch
            for (uint32_t i = 0; i < n_frames; ++i) {
                long q = std::lround(static_cast<double>(mono_out[i]) * 32767.0);
                q = std::clamp(q, -32768L, 32767L);
                if (!pcm_ring.push(static_cast<int16_t>(q))) {
                    rec_ring_dropped.fetch_add(1, std::memory_order_relaxed);
                }
            }
            rec_last_sample_end_mono_ns.store(sample_to_output_ns(s1, s0, host_time_ns), std::memory_order_relaxed);
        }

        total_samples_rendered = s1;
    }

    void emit_json_line(const std::string& json_line) {
        std::lock_guard<std::mutex> lk(stdout_mtx);
        std::cout << json_line << '\n' << std::flush;
    }

    void start_wav_recording(const std::string& path) {
        std::lock_guard<std::mutex> lk(rec_mtx);
        if (rec_file_open) {
            stop_wav_recording_locked();
        }
        pcm_ring.clear();
        rec_ring_dropped.store(0, std::memory_order_relaxed);
        rec_audio_start_mono_ns.store(0, std::memory_order_relaxed);
        rec_render_start_mono_ns.store(0, std::memory_order_relaxed);
        rec_last_sample_end_mono_ns.store(0, std::memory_order_relaxed);
        rec_started_reported.store(false, std::memory_order_release);

        rec_fp.open(path, std::ios::binary | std::ios::trunc);
        if (!rec_fp.is_open()) {
            emit_json_line("{\"event\":\"record_error\",\"error\":\"cannot_open_wav\"}");
            return;
        }
        WavHeader hdr;
        hdr.num_channels = 1;
        hdr.sample_rate = static_cast<uint32_t>(std::llround(sample_rate));
        hdr.bits_per_sample = 16;
        hdr.block_align = 2;
        hdr.byte_rate = hdr.sample_rate * hdr.block_align;
        hdr.data_size = 0;
        hdr.chunk_size = 36;
        rec_fp.write(reinterpret_cast<const char*>(&hdr), sizeof(hdr));
        rec_fp.flush();

        rec_wav_path = path;
        rec_samples_written = 0;
        rec_file_open = true;
        rec_wanted.store(true, std::memory_order_release);
    }

    void flush_pcm_ring_locked() {
        if (!rec_file_open) return;
        int16_t buf[8192];
        while (true) {
            size_t n = pcm_ring.pop_bulk(buf, 8192);
            if (n == 0) break;
            rec_fp.write(reinterpret_cast<const char*>(buf), static_cast<std::streamsize>(n * sizeof(int16_t)));
            rec_samples_written += n;
        }
    }

    void stop_wav_recording_locked() {
        if (!rec_file_open) return;
        rec_wanted.store(false, std::memory_order_release);
        // Wait briefly for in-flight RT callback to finish pushing its block
        std::this_thread::sleep_for(std::chrono::milliseconds(25));
        flush_pcm_ring_locked();

        uint32_t data_bytes = static_cast<uint32_t>(std::min<uint64_t>(rec_samples_written * sizeof(int16_t), 0xFFFFFFFFULL - 36ULL));
        uint32_t riff_sz = 36u + data_bytes;
        rec_fp.seekp(4, std::ios::beg);
        rec_fp.write(reinterpret_cast<const char*>(&riff_sz), sizeof(riff_sz));
        rec_fp.seekp(40, std::ios::beg);
        rec_fp.write(reinterpret_cast<const char*>(&data_bytes), sizeof(data_bytes));
        rec_fp.flush();
        rec_fp.close();

        double dur_s = (sample_rate > 0.0) ? (static_cast<double>(rec_samples_written) / sample_rate) : 0.0;
        int64_t a_start = rec_audio_start_mono_ns.load(std::memory_order_relaxed);
        int64_t a_end = rec_last_sample_end_mono_ns.load(std::memory_order_relaxed);
        if (a_end == 0 && a_start > 0) {
            a_end = a_start + static_cast<int64_t>(std::llround(dur_s * 1e9));
        }
        uint64_t dropped = rec_ring_dropped.load(std::memory_order_relaxed);

        std::ostringstream oss;
        oss << "{\"event\":\"record_stopped\""
            << ",\"wav_path\":\"" << json_escape(rec_wav_path) << "\""
            << ",\"sample_rate\":" << static_cast<uint32_t>(std::llround(sample_rate))
            << ",\"samples_written\":" << rec_samples_written
            << ",\"duration_s\":" << dur_s
            << ",\"audio_start_mono_ns\":" << a_start
            << ",\"audio_end_mono_ns\":" << a_end
            << ",\"ring_dropped_frames\":" << dropped
            << "}";
        rec_file_open = false;
        rec_wav_path.clear();
        emit_json_line(oss.str());
    }
};

OSStatus hal_render_callback(
    void* inRefCon,
    AudioUnitRenderActionFlags* ioActionFlags,
    const AudioTimeStamp* inTimeStamp,
    UInt32 inBusNumber,
    UInt32 inNumberFrames,
    AudioBufferList* ioData
) {
    (void)ioActionFlags;
    (void)inBusNumber;
    auto* eng = static_cast<MetronomeEngine*>(inRefCon);
    if (!eng || !ioData || ioData->mNumberBuffers == 0) return noErr;

    const int64_t cb_ns = uptime_now_ns();
    int64_t host_ns = cb_ns;
    if (inTimeStamp && (inTimeStamp->mFlags & kAudioTimeStampHostTimeValid)) {
        int64_t cand_ns = host_time_to_ns(inTimeStamp->mHostTime);
        if (std::llabs(cand_ns - cb_ns) <= 250000000LL) {
            host_ns = cand_ns;
        }
    }

    float* ch0 = static_cast<float*>(ioData->mBuffers[0].mData);
    if (!ch0) return noErr;

    if (ioData->mBuffers[0].mNumberChannels == 1) {
        eng->render_frames(ch0, inNumberFrames, host_ns, cb_ns);
        for (UInt32 b = 1; b < ioData->mNumberBuffers; ++b) {
            float* chb = static_cast<float*>(ioData->mBuffers[b].mData);
            if (chb) {
                std::memcpy(chb, ch0, inNumberFrames * sizeof(float));
            }
        }
    } else {
        // Interleaved fallback if driver forced interleaved
        const UInt32 nch = ioData->mBuffers[0].mNumberChannels;
        // Render into a stack/scratch buffer up to 4096 frames
        float stack_mono[4096];
        std::vector<float> heap_mono;
        float* mono = stack_mono;
        if (inNumberFrames > 4096) {
            heap_mono.resize(inNumberFrames);
            mono = heap_mono.data();
        }
        eng->render_frames(mono, inNumberFrames, host_ns, cb_ns);
        for (UInt32 i = 0; i < inNumberFrames; ++i) {
            float s = mono[i];
            for (UInt32 c = 0; c < nch; ++c) {
                ch0[i * nch + c] = s;
            }
        }
    }
    return noErr;
}

// Lightweight JSON field extractors for single-line stdin commands
bool extract_json_string(const std::string& line, const std::string& key, std::string& out) {
    std::string pat = "\"" + key + "\"";
    size_t pos = line.find(pat);
    if (pos == std::string::npos) return false;
    pos = line.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    pos = line.find('"', pos + 1);
    if (pos == std::string::npos) return false;
    ++pos;
    std::string val;
    while (pos < line.size()) {
        char c = line[pos++];
        if (c == '\\' && pos < line.size()) {
            char nxt = line[pos++];
            if (nxt == '"' || nxt == '\\' || nxt == '/') val += nxt;
            else if (nxt == 'n') val += '\n';
            else if (nxt == 't') val += '\t';
            else val += nxt;
        } else if (c == '"') {
            out = val;
            return true;
        } else {
            val += c;
        }
    }
    return false;
}

bool extract_json_bool(const std::string& line, const std::string& key, bool& out) {
    std::string pat = "\"" + key + "\"";
    size_t pos = line.find(pat);
    if (pos == std::string::npos) return false;
    pos = line.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < line.size() && (line[pos] == ' ' || line[pos] == '\t')) ++pos;
    if (line.compare(pos, 4, "true") == 0) { out = true; return true; }
    if (line.compare(pos, 5, "false") == 0) { out = false; return true; }
    if (pos < line.size() && line[pos] == '1') { out = true; return true; }
    if (pos < line.size() && line[pos] == '0') { out = false; return true; }
    return false;
}

bool extract_json_double(const std::string& line, const std::string& key, double& out) {
    std::string pat = "\"" + key + "\"";
    size_t pos = line.find(pat);
    if (pos == std::string::npos) return false;
    pos = line.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    ++pos;
    while (pos < line.size() && (line[pos] == ' ' || line[pos] == '\t')) ++pos;
    char* endp = nullptr;
    double v = std::strtod(line.c_str() + pos, &endp);
    if (endp == line.c_str() + pos) return false;
    out = v;
    return true;
}

void print_devices_json(const std::vector<AudioDeviceInfo>& devs, AudioDeviceID def_id, const AudioDeviceInfo* preview, const std::string& reason) {
    std::ostringstream oss;
    oss << "{\"default_output_device_id\":" << def_id
        << ",\"selection_reason\":\"" << json_escape(reason) << "\""
        << ",\"selected_preview_uid\":\"" << json_escape(preview ? preview->uid : "") << "\""
        << ",\"selected_preview_name\":\"" << json_escape(preview ? preview->name : "") << "\""
        << ",\"devices\":[";
    for (size_t i = 0; i < devs.size(); ++i) {
        const auto& d = devs[i];
        if (i > 0) oss << ",";
        oss << "{\"id\":" << d.id
            << ",\"name\":\"" << json_escape(d.name) << "\""
            << ",\"manufacturer\":\"" << json_escape(d.manufacturer) << "\""
            << ",\"uid\":\"" << json_escape(d.uid) << "\""
            << ",\"transport\":\"" << json_escape(d.transport) << "\""
            << ",\"sample_rate\":" << d.sample_rate
            << ",\"output_channels\":" << d.output_channels
            << ",\"is_default_output\":" << (d.is_default_output ? "true" : "false")
            << ",\"matches_viture\":" << (d.matches_viture ? "true" : "false")
            << "}";
    }
    oss << "]}";
    std::cout << oss.str() << '\n' << std::flush;
}

bool set_default_output_device_id(AudioDeviceID dev_id) {
    AudioObjectPropertyAddress addr{
        kAudioHardwarePropertyDefaultOutputDevice,
        kAudioObjectPropertyScopeGlobal,
        kAudioObjectPropertyElementMain
    };
    UInt32 sz = sizeof(dev_id);
    return AudioObjectSetPropertyData(kAudioObjectSystemObject, &addr, 0, nullptr, sz, &dev_id) == noErr;
}

void ensure_device_unmuted_and_full_volume(AudioDeviceID dev_id) {
    for (UInt32 elem : {0u, 1u, 2u}) {
        AudioObjectPropertyAddress mute_addr{
            kAudioDevicePropertyMute,
            kAudioDevicePropertyScopeOutput,
            elem
        };
        Boolean settable = false;
        if (AudioObjectHasProperty(dev_id, &mute_addr) &&
            AudioObjectIsPropertySettable(dev_id, &mute_addr, &settable) == noErr && settable) {
            UInt32 mute_val = 0;
            AudioObjectSetPropertyData(dev_id, &mute_addr, 0, nullptr, sizeof(mute_val), &mute_val);
        }

        AudioObjectPropertyAddress vol_addr{
            kAudioDevicePropertyVolumeScalar,
            kAudioDevicePropertyScopeOutput,
            elem
        };
        settable = false;
        if (AudioObjectHasProperty(dev_id, &vol_addr) &&
            AudioObjectIsPropertySettable(dev_id, &vol_addr, &settable) == noErr && settable) {
            Float32 vol_val = 1.0f;
            AudioObjectSetPropertyData(dev_id, &vol_addr, 0, nullptr, sizeof(vol_val), &vol_val);
        }
    }
}

bool try_start_hal_device(
    const AudioDeviceInfo& dev,
    MetronomeEngine& engine,
    double click_freq_hz,
    double click_ms,
    bool follow_default_output,
    AudioUnit* out_au,
    OSStatus* out_err,
    std::string* out_stage
) {
    *out_au = nullptr;
    *out_err = noErr;
    if (out_stage) *out_stage = "";

    AudioComponentDescription desc{};
    desc.componentType = kAudioUnitType_Output;
    desc.componentSubType = follow_default_output ? kAudioUnitSubType_DefaultOutput : kAudioUnitSubType_HALOutput;
    desc.componentManufacturer = kAudioUnitManufacturer_Apple;
    AudioComponent comp = AudioComponentFindNext(nullptr, &desc);
    AudioUnit au = nullptr;
    OSStatus st = noErr;
    if (!comp || (st = AudioComponentInstanceNew(comp, &au)) != noErr || !au) {
        *out_err = st;
        if (out_stage) *out_stage = "AudioComponentInstanceNew";
        return false;
    }

    if (!follow_default_output) {
        UInt32 enable_io = 1;
        UInt32 disable_io = 0;
        AudioUnitSetProperty(au, kAudioOutputUnitProperty_EnableIO, kAudioUnitScope_Output, 0, &enable_io, sizeof(enable_io));
        AudioUnitSetProperty(au, kAudioOutputUnitProperty_EnableIO, kAudioUnitScope_Input, 1, &disable_io, sizeof(disable_io));

        AudioDeviceID target_id = dev.id;
        st = AudioUnitSetProperty(
            au, kAudioOutputUnitProperty_CurrentDevice, kAudioUnitScope_Global, 0, &target_id, sizeof(target_id)
        );
        if (st != noErr) {
            AudioComponentInstanceDispose(au);
            *out_err = st;
            if (out_stage) *out_stage = "CurrentDevice";
            return false;
        }
    }

    AudioStreamBasicDescription dev_fmt{};
    UInt32 fmt_sz = sizeof(dev_fmt);
    OSStatus fmt_st = AudioUnitGetProperty(au, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Output, 0, &dev_fmt, &fmt_sz);
    double dev_sr = (fmt_st == noErr && dev_fmt.mSampleRate > 1000.0) ? dev_fmt.mSampleRate : dev.sample_rate;
    UInt32 dev_ch = (fmt_st == noErr && dev_fmt.mChannelsPerFrame >= 1) ? dev_fmt.mChannelsPerFrame : static_cast<UInt32>(std::max(1, dev.output_channels));

    AudioStreamBasicDescription render_fmt{};
    render_fmt.mSampleRate = dev_sr;
    render_fmt.mFormatID = kAudioFormatLinearPCM;
    render_fmt.mFormatFlags = kAudioFormatFlagIsFloat | kAudioFormatFlagIsPacked | kAudioFormatFlagIsNonInterleaved;
    render_fmt.mBytesPerPacket = sizeof(float);
    render_fmt.mFramesPerPacket = 1;
    render_fmt.mBytesPerFrame = sizeof(float);
    render_fmt.mChannelsPerFrame = dev_ch;
    render_fmt.mBitsPerChannel = 32;

    st = AudioUnitSetProperty(au, kAudioUnitProperty_StreamFormat, kAudioUnitScope_Input, 0, &render_fmt, sizeof(render_fmt));
    if (st != noErr) {
        AudioComponentInstanceDispose(au);
        *out_err = st;
        if (out_stage) *out_stage = "StreamFormat";
        return false;
    }

    engine.sample_rate = dev_sr;
    engine.output_latency_frames = get_device_output_latency_frames(dev.id);
    engine.build_click(click_freq_hz, click_ms);

    AURenderCallbackStruct cb{};
    cb.inputProc = hal_render_callback;
    cb.inputProcRefCon = &engine;
    st = AudioUnitSetProperty(au, kAudioUnitProperty_SetRenderCallback, kAudioUnitScope_Input, 0, &cb, sizeof(cb));
    if (st != noErr) {
        AudioComponentInstanceDispose(au);
        *out_err = st;
        if (out_stage) *out_stage = "SetRenderCallback";
        return false;
    }

    st = AudioUnitInitialize(au);
    if (st != noErr) {
        AudioComponentInstanceDispose(au);
        *out_err = st;
        if (out_stage) *out_stage = "AudioUnitInitialize";
        return false;
    }

    st = AudioOutputUnitStart(au);
    if (st != noErr) {
        AudioUnitUninitialize(au);
        AudioComponentInstanceDispose(au);
        *out_err = st;
        if (out_stage) *out_stage = "AudioOutputUnitStart";
        return false;
    }

    *out_au = au;
    return true;
}

} // namespace

int main(int argc, char** argv) {
    ensure_timebase();

    bool list_devices = false;
    bool set_default_viture = false;
    std::string device_policy = "auto";
    std::string prefer_match = "viture,luma";
    double init_bpm = 100.0;
    double init_vol = 0.70;
    double click_freq_hz = 1046.5;
    double click_ms = 35.0;
    bool init_enabled = false;
    double null_sr = 48000.0;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        auto need_val = [&](const char* flag) -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value for " << flag << "\n";
                std::exit(2);
            }
            return argv[++i];
        };
        if (arg == "--list-devices") {
            list_devices = true;
        } else if (arg == "--set-default-viture") {
            set_default_viture = true;
        } else if (arg == "--device") {
            device_policy = need_val("--device");
        } else if (arg == "--prefer-match") {
            prefer_match = need_val("--prefer-match");
        } else if (arg == "--bpm") {
            init_bpm = std::stod(need_val("--bpm"));
        } else if (arg == "--volume") {
            init_vol = std::stod(need_val("--volume"));
        } else if (arg == "--click-freq") {
            click_freq_hz = std::stod(need_val("--click-freq"));
        } else if (arg == "--click-ms") {
            click_ms = std::stod(need_val("--click-ms"));
        } else if (arg == "--enabled") {
            if (i + 1 < argc && argv[i + 1][0] != '-') {
                std::string v = to_lower_ascii(need_val("--enabled"));
                init_enabled = (v == "1" || v == "true" || v == "yes" || v == "on");
            } else {
                init_enabled = true;
            }
        } else if (arg == "--sample-rate") {
            null_sr = std::stod(need_val("--sample-rate"));
        } else if (arg == "--help" || arg == "-h") {
            std::cout << "anda_audio_metronome [--list-devices] [--device auto|default|null|NAME_OR_UID] "
                      << "[--prefer-match viture,luma] [--bpm 100] [--volume 0.7] "
                      << "[--click-freq 1046.5] [--click-ms 35] [--enabled 0|1]\n";
            return 0;
        }
    }

    std::vector<std::string> keywords = split_csv(prefer_match);
    if (keywords.empty()) keywords = {"viture", "luma"};

    AudioDeviceID default_id = kAudioObjectUnknown;
    auto devices = enumerate_output_devices(keywords, &default_id);
    std::string sel_reason;
    const AudioDeviceInfo* selected = select_device_from_list(devices, device_policy, default_id, &sel_reason);

    if (list_devices) {
        print_devices_json(devices, default_id, selected, sel_reason);
        return 0;
    }

    if (set_default_viture) {
        const AudioDeviceInfo* vdev = nullptr;
        for (const auto& d : devices) {
            if (d.matches_viture) {
                vdev = &d;
                break;
            }
        }
        bool changed = false;
        bool ok = false;
        if (vdev) {
            if (vdev->id == default_id) {
                ok = true;
            } else {
                ok = set_default_output_device_id(vdev->id);
                changed = ok;
            }
            ensure_device_unmuted_and_full_volume(vdev->id);
        }
        std::ostringstream oss;
        oss << "{\"viture_found\":" << (vdev ? "true" : "false")
            << ",\"changed\":" << (changed ? "true" : "false")
            << ",\"ok\":" << (ok ? "true" : "false")
            << ",\"previous_device_id\":" << default_id
            << ",\"device_id\":" << (vdev ? static_cast<int64_t>(vdev->id) : -1)
            << ",\"device_name\":\"" << json_escape(vdev ? vdev->name : "") << "\""
            << "}";
        std::cout << oss.str() << '\n' << std::flush;
        return 0;
    }

    MetronomeEngine engine;
    engine.target_bpm.store(std::clamp(init_bpm, 30.0, 240.0), std::memory_order_relaxed);
    engine.target_volume.store(std::clamp(init_vol, 0.0, 1.0), std::memory_order_relaxed);
    engine.target_enabled.store(init_enabled, std::memory_order_relaxed);

    bool use_null_mode = (to_lower_ascii(device_policy) == "null");
    if (use_null_mode) {
        sel_reason = "explicit_null_mode";
    }
    AudioUnit au = nullptr;
    std::string active_name = "NullVirtualClock";
    std::string active_uid = "null";
    std::string active_transport = "Virtual";
    bool active_matched_viture = false;
    std::string active_mode = "null";
    int64_t viture_start_error = 0;

    if (!use_null_mode) {
        if (!selected) {
            std::cerr << "No CoreAudio output devices available; falling back to null mode\n";
            use_null_mode = true;
            sel_reason = "no_coreaudio_devices_fallback_null";
        } else {
            OSStatus err = noErr;
            std::string stage;
            const AudioDeviceInfo* active_dev = selected;
            const bool follow_def = selected->is_default_output;
            if (!try_start_hal_device(*selected, engine, click_freq_hz, click_ms, follow_def, &au, &err, &stage)) {
                OSStatus primary_err = err;
                std::cerr << "HAL start failed for device '" << selected->name << "' (id=" << selected->id
                          << ") at " << stage << " status=" << primary_err << "\n";
                const AudioDeviceInfo* fallback_dev = nullptr;
                for (const auto& d : devices) {
                    if ((d.id == default_id || d.is_default_output) && d.id != selected->id) {
                        fallback_dev = &d;
                        break;
                    }
                }
                if (fallback_dev && try_start_hal_device(*fallback_dev, engine, click_freq_hz, click_ms, true, &au, &err, &stage)) {
                    viture_start_error = static_cast<int64_t>(primary_err);
                    active_dev = fallback_dev;
                    sel_reason = selected->matches_viture
                        ? "viture_start_failed_fallback_default"
                        : "selected_start_failed_fallback_default";
                } else {
                    std::cerr << "Fallback HAL start also failed at " << stage << " status=" << err << "\n";
                    return 8;
                }
            }

            active_name = active_dev->name;
            active_uid = active_dev->uid;
            active_transport = active_dev->transport;
            active_matched_viture = active_dev->matches_viture;
            active_mode = "coreaudio";
        }
    }

    if (use_null_mode) {
        engine.sample_rate = std::clamp(null_sr, 16000.0, 192000.0);
        engine.output_latency_frames = 0;
        engine.build_click(click_freq_hz, click_ms);
        if (sel_reason.empty()) sel_reason = "explicit_null_mode";
    }

    // Virtual RT clock thread when in null mode
    std::thread null_thread;
    if (use_null_mode) {
        null_thread = std::thread([&]() {
            pthread_setname_np("anda-audio-null-rt");
            const uint32_t block_frames = 256; // ~5.33 ms @ 48kHz
            std::vector<float> buf(block_frames, 0.0f);
            const int64_t origin_ns = uptime_now_ns();
            uint64_t block_idx = 0;
            while (!engine.quit_requested.load(std::memory_order_acquire)) {
                int64_t target_ns = origin_ns + static_cast<int64_t>(std::llround(
                    static_cast<double>(block_idx * block_frames) * 1.0e9 / engine.sample_rate
                ));
                int64_t now_ns = uptime_now_ns();
                if (target_ns > now_ns) {
                    mach_wait_until(ns_to_host_time(target_ns));
                }
                int64_t cb_ns = uptime_now_ns();
                engine.render_frames(buf.data(), block_frames, target_ns, cb_ns);
                ++block_idx;
            }
        });
    }

    // Non-RT event + WAV writer thread
    std::thread worker_thread([&]() {
        pthread_setname_np("anda-audio-io");
        bool last_rec_started = false;
        while (!engine.quit_requested.load(std::memory_order_acquire)) {
            bool did_work = false;
            BeatRecord b;
            while (engine.beat_ring.pop(b)) {
                did_work = true;
                std::ostringstream oss;
                oss << "{\"event\":\"beat\""
                    << ",\"beat_index\":" << b.beat_index
                    << ",\"segment_beat_idx\":" << b.segment_beat_idx
                    << ",\"bpm\":" << b.bpm
                    << ",\"volume\":" << b.volume
                    << ",\"scheduled_mono_ns\":" << b.scheduled_mono_ns
                    << ",\"render_callback_mono_ns\":" << b.render_callback_mono_ns
                    << ",\"host_time_mono_ns\":" << b.host_time_mono_ns
                    << ",\"actual_output_mono_ns\":" << b.actual_output_mono_ns
                    << ",\"timing_error_ms\":" << b.timing_error_ms
                    << ",\"target_sample\":" << b.target_sample
                    << ",\"offset_frames\":" << b.offset_frames
                    << "}";
                engine.emit_json_line(oss.str());
            }

            {
                std::lock_guard<std::mutex> lk(engine.rec_mtx);
                if (engine.rec_file_open) {
                    bool started_now = engine.rec_started_reported.load(std::memory_order_acquire);
                    if (started_now && !last_rec_started) {
                        last_rec_started = true;
                        std::ostringstream oss;
                        oss << "{\"event\":\"record_started\""
                            << ",\"wav_path\":\"" << json_escape(engine.rec_wav_path) << "\""
                            << ",\"sample_rate\":" << static_cast<uint32_t>(std::llround(engine.sample_rate))
                            << ",\"audio_start_mono_ns\":" << engine.rec_audio_start_mono_ns.load(std::memory_order_relaxed)
                            << ",\"audio_render_start_mono_ns\":" << engine.rec_render_start_mono_ns.load(std::memory_order_relaxed)
                            << "}";
                        engine.emit_json_line(oss.str());
                    }
                    engine.flush_pcm_ring_locked();
                    did_work = true;
                } else {
                    last_rec_started = false;
                }
            }

            if (!did_work) {
                std::this_thread::sleep_for(std::chrono::milliseconds(4));
            } else {
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
        }
        // Final drain on exit
        BeatRecord b;
        while (engine.beat_ring.pop(b)) {
            std::ostringstream oss;
            oss << "{\"event\":\"beat\""
                << ",\"beat_index\":" << b.beat_index
                << ",\"segment_beat_idx\":" << b.segment_beat_idx
                << ",\"bpm\":" << b.bpm
                << ",\"volume\":" << b.volume
                << ",\"scheduled_mono_ns\":" << b.scheduled_mono_ns
                << ",\"render_callback_mono_ns\":" << b.render_callback_mono_ns
                << ",\"host_time_mono_ns\":" << b.host_time_mono_ns
                << ",\"actual_output_mono_ns\":" << b.actual_output_mono_ns
                << ",\"timing_error_ms\":" << b.timing_error_ms
                << ",\"target_sample\":" << b.target_sample
                << ",\"offset_frames\":" << b.offset_frames
                << "}";
            engine.emit_json_line(oss.str());
        }
    });

    double out_lat_ms = (engine.sample_rate > 0.0)
        ? (static_cast<double>(engine.output_latency_frames) * 1000.0 / engine.sample_rate)
        : 0.0;
    {
        std::ostringstream oss;
        oss << "{\"event\":\"ready\""
            << ",\"mode\":\"" << active_mode << "\""
            << ",\"selection_reason\":\"" << json_escape(sel_reason) << "\""
            << ",\"device_name\":\"" << json_escape(active_name) << "\""
            << ",\"device_uid\":\"" << json_escape(active_uid) << "\""
            << ",\"device_transport\":\"" << json_escape(active_transport) << "\""
            << ",\"matched_viture\":" << (active_matched_viture ? "true" : "false")
            << ",\"viture_start_error\":" << viture_start_error
            << ",\"default_output_device_id\":" << default_id
            << ",\"sample_rate\":" << engine.sample_rate
            << ",\"output_latency_frames\":" << engine.output_latency_frames
            << ",\"output_latency_ms\":" << out_lat_ms
            << ",\"enabled\":" << (engine.target_enabled.load() ? "true" : "false")
            << ",\"bpm\":" << engine.target_bpm.load()
            << ",\"volume\":" << engine.target_volume.load()
            << "}";
        engine.emit_json_line(oss.str());
    }

    // Read JSON commands line by line from stdin
    std::string line;
    while (std::getline(std::cin, line)) {
        if (line.empty()) continue;
        std::string cmd;
        if (!extract_json_string(line, "cmd", cmd)) continue;
        cmd = to_lower_ascii(cmd);

        if (cmd == "set_enabled") {
            bool en = false;
            if (extract_json_bool(line, "enabled", en)) {
                engine.target_enabled.store(en, std::memory_order_release);
                std::ostringstream oss;
                oss << "{\"event\":\"state\",\"enabled\":" << (en ? "true" : "false")
                    << ",\"bpm\":" << engine.target_bpm.load()
                    << ",\"volume\":" << engine.target_volume.load()
                    << ",\"mono_ns\":" << uptime_now_ns() << "}";
                engine.emit_json_line(oss.str());
            }
        } else if (cmd == "set_bpm") {
            double bpm = 100.0;
            if (extract_json_double(line, "bpm", bpm)) {
                bpm = std::clamp(bpm, 30.0, 240.0);
                engine.target_bpm.store(bpm, std::memory_order_release);
                std::ostringstream oss;
                oss << "{\"event\":\"state\",\"enabled\":" << (engine.target_enabled.load() ? "true" : "false")
                    << ",\"bpm\":" << bpm
                    << ",\"volume\":" << engine.target_volume.load()
                    << ",\"mono_ns\":" << uptime_now_ns() << "}";
                engine.emit_json_line(oss.str());
            }
        } else if (cmd == "set_volume") {
            double vol = 0.7;
            if (extract_json_double(line, "volume", vol)) {
                vol = std::clamp(vol, 0.0, 1.0);
                engine.target_volume.store(vol, std::memory_order_release);
                std::ostringstream oss;
                oss << "{\"event\":\"state\",\"enabled\":" << (engine.target_enabled.load() ? "true" : "false")
                    << ",\"bpm\":" << engine.target_bpm.load()
                    << ",\"volume\":" << vol
                    << ",\"mono_ns\":" << uptime_now_ns() << "}";
                engine.emit_json_line(oss.str());
            }
        } else if (cmd == "record_start") {
            std::string wav_path;
            if (extract_json_string(line, "wav_path", wav_path) && !wav_path.empty()) {
                engine.start_wav_recording(wav_path);
            }
        } else if (cmd == "record_stop") {
            std::lock_guard<std::mutex> lk(engine.rec_mtx);
            engine.stop_wav_recording_locked();
        } else if (cmd == "status") {
            std::ostringstream oss;
            oss << "{\"event\":\"status\""
                << ",\"mode\":\"" << active_mode << "\""
                << ",\"device_name\":\"" << json_escape(active_name) << "\""
                << ",\"matched_viture\":" << (active_matched_viture ? "true" : "false")
                << ",\"enabled\":" << (engine.target_enabled.load() ? "true" : "false")
                << ",\"bpm\":" << engine.target_bpm.load()
                << ",\"volume\":" << engine.target_volume.load()
                << ",\"mono_ns\":" << uptime_now_ns() << "}";
            engine.emit_json_line(oss.str());
        } else if (cmd == "quit") {
            break;
        }
    }

    // Clean shutdown
    {
        std::lock_guard<std::mutex> lk(engine.rec_mtx);
        if (engine.rec_file_open) {
            engine.stop_wav_recording_locked();
        }
    }
    engine.quit_requested.store(true, std::memory_order_release);

    if (au) {
        AudioOutputUnitStop(au);
        AudioUnitUninitialize(au);
        AudioComponentInstanceDispose(au);
        au = nullptr;
    }
    if (null_thread.joinable()) {
        null_thread.join();
    }
    if (worker_thread.joinable()) {
        worker_thread.join();
    }
    engine.emit_json_line("{\"event\":\"shutdown\"}");
    return 0;
}
