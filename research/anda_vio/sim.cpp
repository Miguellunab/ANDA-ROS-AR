// Simulador de dispositivo: reproduce una grabación ASL (EuRoC/TUM-VI) o un export ANDA
// al ritmo del reloj del sensor, como si las gafas estuvieran conectadas. Paquetes (stream.h) por stdout.
// Fallos en vivo por stdin ("dark 5", "nocam 5", "noimu 1", "unplug 3", "quit") o por argumento fault=dark@80:5.
// stderr lleva "PREVIEW t_ns jpeg_base64" para el visor.
#include <poll.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <thread>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include "stream.h"

struct Event {
  int64_t t;
  bool frame;
  double imu[6];
  std::string left, right;
};
struct Fault {
  double at, len;
  std::string kind;
};

static std::vector<Event> load_asl(const std::string &root) {
  std::vector<Event> events;
  const std::string mav = root + "/mav0/";
  for (const std::string name : {"imu0", "cam0"}) {
    std::ifstream file(mav + name + "/data.csv");
    if (!file)
      return {};
    for (std::string row; std::getline(file, row);) {
      if (row.empty() || row[0] == '#')
        continue;
      std::replace(row.begin(), row.end(), ',', ' ');
      std::istringstream in(row);
      Event e{};
      e.frame = name == "cam0";
      in >> e.t;
      if (e.frame) {
        e.left = mav + "cam0/data/" + std::to_string(e.t) + ".png";
        e.right = mav + "cam1/data/" + std::to_string(e.t) + ".png";
      } else {
        for (double &v : e.imu)
          in >> v;
      }
      events.push_back(e);
    }
  }
  return events;
}

// Export del grabador ANDA: events.jsonl. Se usa el reloj del SDK (segundos) para IMU y estéreo.
static std::vector<Event> load_anda(const std::string &root) {
  std::vector<Event> events;
  std::ifstream file(root + "/events.jsonl");
  auto field = [](const std::string &row, const std::string &key) {
    const auto at = row.find("\"" + key + "\": ");
    return at == std::string::npos ? std::string() : row.substr(at + key.size() + 4);
  };
  for (std::string row; std::getline(file, row);) {
    const bool imu = row.find("\"stream\": \"imu\"") != std::string::npos;
    const bool stereo = row.find("\"stream\": \"stereo\"") != std::string::npos;
    if (!imu && !stereo)
      continue;
    Event e{};
    e.frame = stereo;
    e.t = (int64_t)(std::stod(field(row, "sdk_time")) * 1e9);
    if (imu) {
      // El SDK entrega acelerómetro y luego giroscopio; el protocolo lleva giroscopio primero.
      std::string values = field(row, "values").substr(1);
      std::replace(values.begin(), values.end(), ',', ' ');
      std::istringstream in(values);
      for (int i = 0; i < 6; i++)
        in >> e.imu[(i + 3) % 6];
    } else {
      auto path = [&](const std::string &key) {
        const std::string tail = field(row, key);
        return tail.empty() ? tail : root + "/" + tail.substr(1, tail.find('"', 1) - 1);
      };
      e.left = path("left0"), e.right = path("right0");
      if (e.left.empty() || e.right.empty())
        continue;
    }
    events.push_back(e);
  }
  return events;
}

static cv::Mat load_image(const std::string &path) {
  cv::Mat image = cv::imread(path, cv::IMREAD_UNCHANGED);
  if (image.type() == CV_16UC1)
    image.convertTo(image, CV_8UC1, 1.0 / 256.0);
  if (image.empty() || image.type() != CV_8UC1)
    throw std::runtime_error("Cannot read " + path);
  return image;
}

static std::string base64(const std::vector<uchar> &in) {
  static const char *table = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  for (size_t i = 0; i < in.size(); i += 3) {
    const unsigned n = in[i] << 16 | (i + 1 < in.size() ? in[i + 1] << 8 : 0) | (i + 2 < in.size() ? in[i + 2] : 0);
    out += table[n >> 18];
    out += table[(n >> 12) & 63];
    out += i + 1 < in.size() ? table[(n >> 6) & 63] : '=';
    out += i + 2 < in.size() ? table[n & 63] : '=';
  }
  return out;
}

static void send(char type, int64_t t, const void *data, uint32_t len) {
  Header h{type, {0, 0, 0}, len, t, clock_ns()};
  if (fwrite(&h, sizeof h, 1, stdout) != 1 || (len && fwrite(data, 1, len, stdout) != len) || fflush(stdout))
    throw std::runtime_error("Output closed");
}

int main(int argc, char **argv) try {
  if (argc < 2) {
    fprintf(stderr, "usage: anda_sim DATASET [speed=1 cam_delay_ms=15 preview_hz=0 duration=0 fault=KIND@S:LEN ...]\n");
    return 2;
  }
  std::map<std::string, double> arg = {{"speed", 1}, {"cam_delay_ms", 15}, {"preview_hz", 0}, {"duration", 0}};
  std::vector<Fault> faults;
  for (int i = 2; i < argc; i++) {
    const std::string s = argv[i];
    const auto eq = s.find('=');
    if (eq == std::string::npos)
      throw std::runtime_error("Unknown argument " + s);
    if (s.substr(0, eq) == "fault") {
      const auto at = s.find('@'), colon = s.find(':');
      faults.push_back({std::stod(s.substr(at + 1)), std::stod(s.substr(colon + 1)), s.substr(eq + 1, at - eq - 1)});
    } else if (arg.count(s.substr(0, eq))) {
      arg[s.substr(0, eq)] = std::stod(s.substr(eq + 1));
    } else {
      throw std::runtime_error("Unknown argument " + s);
    }
  }
  std::vector<Event> events = load_asl(argv[1]);
  if (events.empty())
    events = load_anda(argv[1]);
  if (events.empty())
    throw std::runtime_error("No recording found");
  // Las imágenes llegan cam_delay_ms después que la IMU de su mismo instante (exposición + transporte).
  const int64_t delay = arg["cam_delay_ms"] * 1e6;
  auto due = [&](const Event &e) { return e.t + (e.frame ? delay : 0); };
  std::stable_sort(events.begin(), events.end(), [&](const Event &a, const Event &b) { return due(a) < due(b); });

  const int64_t first = events.front().t;
  const int64_t wall0 = clock_ns();
  double next_preview = 0;
  std::string commands;
  std::vector<uint8_t> packet;
  for (const Event &e : events) {
    const double t = (e.t - first) * 1e-9;
    if (arg["duration"] > 0 && t > arg["duration"])
      break;
    // Decodificar antes de esperar para no retrasar la entrega.
    cv::Mat left, right;
    if (e.frame) {
      left = load_image(e.left), right = load_image(e.right);
    }
    const int64_t target = wall0 + (int64_t)((due(e) - first) / arg["speed"]);
    const int64_t wait = target - clock_ns();
    if (wait > 0)
      std::this_thread::sleep_for(std::chrono::nanoseconds(wait));

    pollfd in{0, POLLIN, 0};
    while (poll(&in, 1, 0) > 0 && (in.revents & POLLIN)) {
      char buffer[256];
      const ssize_t n = read(0, buffer, sizeof buffer);
      if (n <= 0)
        break;
      commands.append(buffer, n);
    }
    for (size_t end; (end = commands.find('\n')) != std::string::npos;) {
      std::istringstream line(commands.substr(0, end));
      commands.erase(0, end + 1);
      std::string kind;
      double len = 0;
      line >> kind >> len;
      if (kind == "quit")
        return 0;
      faults.push_back({t, len, kind});
    }
    auto active = [&](const char *kind) {
      for (const Fault &f : faults)
        if (f.kind == kind && t >= f.at && t < f.at + f.len)
          return true;
      return false;
    };
    const bool unplugged = active("unplug");

    if (!e.frame) {
      if (!unplugged && !active("noimu"))
        send('I', e.t, e.imu, sizeof e.imu);
      continue;
    }
    if (unplugged || active("nocam"))
      continue;
    if (active("dark"))
      left = cv::Mat::zeros(left.size(), CV_8UC1), right = cv::Mat::zeros(right.size(), CV_8UC1);
    const uint32_t size[2] = {(uint32_t)left.cols, (uint32_t)left.rows};
    const size_t pixels = left.total();
    packet.resize(8 + 2 * pixels);
    std::memcpy(packet.data(), size, 8);
    std::memcpy(packet.data() + 8, left.data, pixels);
    std::memcpy(packet.data() + 8 + pixels, right.data, pixels);
    send('F', e.t, packet.data(), packet.size());
    if (arg["preview_hz"] > 0 && t >= next_preview) {
      next_preview = t + 1.0 / arg["preview_hz"] - 0.01;
      std::vector<uchar> jpeg;
      cv::imencode(".jpg", left, jpeg, {cv::IMWRITE_JPEG_QUALITY, 60});
      fprintf(stderr, "PREVIEW %lld %s\n", (long long)e.t, base64(jpeg).c_str());
    }
  }
} catch (const std::exception &error) {
  fprintf(stderr, "%s\n", error.what());
  return 1;
}
