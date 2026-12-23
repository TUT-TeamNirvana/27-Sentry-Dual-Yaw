#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "serial/serial.h"
#include "tools/crc.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/yaml.hpp"

namespace dummy_comm
{

using namespace std::chrono_literals;

struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode = 0;  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};  // wxyz顺序
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float pitch = 0.0f;
  float pitch_vel = 0.0f;
  float bullet_speed = 0.0f;
  uint16_t bullet_count = 0;  // 子弹累计发送次数
  uint16_t crc16 = 0;
};

static_assert(sizeof(GimbalToVision) == 43);

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};  // [0..1]   2B
  uint8_t mode = 0;              // [2]      1B: 0: 不控制, 1: 主自瞄不开火, 2: 主自瞄开火, 3: 四路辅助(大Yaw相对角)
  float yaw = 0.0f;              // [3..6]   4B: 主自瞄世界系目标 yaw (rad)
  float yaw_vel = 0.0f;          // [7..10]  4B
  float yaw_acc = 0.0f;          // [11..14] 4B
  float pitch = 0.0f;            // [15..18] 4B: 主自瞄世界系目标 pitch (rad)
  float pitch_vel = 0.0f;        // [19..22] 4B
  float pitch_acc = 0.0f;        // [23..26] 4B
  float big_yaw_yaw = 0.0f;      // [27..30] 4B: 四路辅助大 Yaw 坐标系目标 yaw (rad, 左正右负)
  float big_yaw_pitch = 0.0f;    // [31..34] 4B: 四路辅助大 Yaw 坐标系目标 pitch (rad, 下正上负)
  uint16_t crc16 = 0;            // [35..36] 2B: CRC16 over bytes [0..34]
};

static_assert(sizeof(VisionToGimbal) == 37);
static_assert(offsetof(VisionToGimbal, big_yaw_yaw) == 27);
static_assert(offsetof(VisionToGimbal, big_yaw_pitch) == 31);
static_assert(offsetof(VisionToGimbal, crc16) == 35);

enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  GimbalMode mode = GimbalMode::IDLE;
  uint8_t raw_mode = 0;
  float q[4] = {1.0f, 0.0f, 0.0f, 0.0f};
  float yaw = 0.0f;
  float yaw_vel = 0.0f;
  float pitch = 0.0f;
  float pitch_vel = 0.0f;
  float bullet_speed = 0.0f;
  uint16_t bullet_count = 0;
};

struct RxStats
{
  uint64_t valid_frames = 0;
  uint64_t crc_errors = 0;
  uint64_t io_errors = 0;
  uint64_t skipped_bytes = 0;
  std::vector<uint8_t> sample_skipped;
};

std::string format_hex(const uint8_t * data, size_t len)
{
  std::ostringstream oss;
  oss << std::hex << std::setfill('0');
  for (size_t i = 0; i < len; ++i) {
    if (i > 0) oss << ' ';
    oss << std::setw(2) << static_cast<unsigned int>(data[i]);
  }
  return oss.str();
}

VisionToGimbal build_tx_frame(
  uint8_t mode, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc, float big_yaw_yaw, float big_yaw_pitch)
{
  if (mode > 3) {
    throw std::invalid_argument("VisionToGimbal mode must be 0..3");
  }
  const bool floats_ok = std::isfinite(yaw) && std::isfinite(yaw_vel) && std::isfinite(yaw_acc) &&
                         std::isfinite(pitch) && std::isfinite(pitch_vel) &&
                         std::isfinite(pitch_acc) && std::isfinite(big_yaw_yaw) &&
                         std::isfinite(big_yaw_pitch);
  if (!floats_ok) {
    throw std::invalid_argument("VisionToGimbal payload contains NaN or Inf");
  }

  VisionToGimbal frame{};
  frame.head[0] = 'S';
  frame.head[1] = 'P';
  frame.mode = mode;
  frame.yaw = yaw;
  frame.yaw_vel = yaw_vel;
  frame.yaw_acc = yaw_acc;
  frame.pitch = pitch;
  frame.pitch_vel = pitch_vel;
  frame.pitch_acc = pitch_acc;
  frame.big_yaw_yaw = big_yaw_yaw;
  frame.big_yaw_pitch = big_yaw_pitch;
  frame.crc16 = tools::get_crc16(
    reinterpret_cast<const uint8_t *>(&frame), sizeof(frame) - sizeof(frame.crc16));
  return frame;
}

class GimbalDummyComm
{
public:
  GimbalDummyComm(const std::string & com_port, uint32_t baudrate) : com_port_(com_port)
  {
    serial_.setPort(com_port_);
    serial_.setBaudrate(baudrate);
    auto timeout = serial::Timeout::simpleTimeout(20);
    serial_.setTimeout(timeout);
    serial_.open();
    thread_ = std::thread(&GimbalDummyComm::read_thread, this);
  }

  void discard_output()
  {
    if (serial_.isOpen()) {
      try {
        serial_.flushOutput();
      } catch (const std::exception & e) {
        tools::logger()->warn("[DummyGimbal] Failed to flush serial output: {}", e.what());
      }
    }
  }

  ~GimbalDummyComm()
  {
    quit_ = true;
    rx_cv_.notify_all();
    if (thread_.joinable()) thread_.join();
    if (serial_.isOpen()) {
      try {
        serial_.close();
      } catch (const std::exception & e) {
        tools::logger()->warn("[DummyGimbal] Failed to close serial: {}", e.what());
      }
    }
  }

  bool wait_first_rx(
    const tools::Exiter & exiter, std::chrono::steady_clock::time_point has_deadline_tp,
    bool has_deadline)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    while (!quit_ && !exiter.exit() && stats_.valid_frames == 0) {
      if (has_deadline && std::chrono::steady_clock::now() >= has_deadline_tp) {
        return false;
      }
      rx_cv_.wait_for(lock, 50ms);
    }
    return stats_.valid_frames > 0;
  }

  bool send(const VisionToGimbal & frame)
  {
    try {
      const size_t written =
        serial_.write(reinterpret_cast<const uint8_t *>(&frame), sizeof(frame));
      if (written != sizeof(frame)) {
        tools::logger()->warn(
          "[DummyGimbal] Short write: {}/{} bytes", written, sizeof(frame));
        return false;
      }
      return true;
    } catch (const std::exception & e) {
      tools::logger()->warn("[DummyGimbal] Failed to write serial: {}", e.what());
      return false;
    }
  }

  GimbalState state() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return state_;
  }

  RxStats stats() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stats_;
  }

  static std::string str(GimbalMode mode)
  {
    switch (mode) {
      case GimbalMode::IDLE:
        return "IDLE";
      case GimbalMode::AUTO_AIM:
        return "AUTO_AIM";
      case GimbalMode::SMALL_BUFF:
        return "SMALL_BUFF";
      case GimbalMode::BIG_BUFF:
        return "BIG_BUFF";
      default:
        return "INVALID";
    }
  }

private:
  void record_skipped_byte(uint8_t byte)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stats_.skipped_bytes++;
    if (stats_.sample_skipped.size() < 16) {
      stats_.sample_skipped.push_back(byte);
    }
  }

  bool read_exact(uint8_t * buffer, size_t size)
  {
    size_t received = 0;
    int idle_rounds = 0;
    while (received < size && !quit_) {
      const size_t n = serial_.read(buffer + received, size - received);
      if (n > 0) {
        received += n;
        idle_rounds = 0;
      } else {
        // Wait at most a few timeout intervals for the rest of an in-progress frame.
        if (++idle_rounds >= 3) {
          return false;
        }
      }
    }
    return received == size;
  }

  void read_thread()
  {
    tools::logger()->info("[DummyGimbal] read_thread started on {}", com_port_);

    while (!quit_) {
      try {
        uint8_t b = 0;
        if (serial_.read(&b, 1) != 1) {
          continue;
        }

        if (b != 'S') {
          record_skipped_byte(b);
          continue;
        }

        // Handle consecutive 'S' bytes before checking 'P'.
        bool synced = false;
        while (!quit_) {
          uint8_t b2 = 0;
          if (serial_.read(&b2, 1) != 1) {
            record_skipped_byte('S');
            break;
          }
          if (b2 == 'P') {
            synced = true;
            break;
          }
          record_skipped_byte('S');
          if (b2 != 'S') {
            record_skipped_byte(b2);
            break;
          }
        }

        if (!synced) continue;

        rx_data_.head[0] = 'S';
        rx_data_.head[1] = 'P';
        if (!read_exact(
              reinterpret_cast<uint8_t *>(&rx_data_) + sizeof(rx_data_.head),
              sizeof(rx_data_) - sizeof(rx_data_.head))) {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.crc_errors++;
          continue;
        }

        if (!tools::check_crc16(reinterpret_cast<const uint8_t *>(&rx_data_), sizeof(rx_data_))) {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.crc_errors++;
          tools::logger()->debug("[DummyGimbal] CRC16 check failed.");
          continue;
        }

        {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.valid_frames++;
          state_.raw_mode = rx_data_.mode;
          std::memcpy(state_.q, rx_data_.q, sizeof(rx_data_.q));
          state_.yaw = rx_data_.yaw;
          state_.yaw_vel = rx_data_.yaw_vel;
          state_.pitch = rx_data_.pitch;
          state_.pitch_vel = rx_data_.pitch_vel;
          state_.bullet_speed = rx_data_.bullet_speed;
          state_.bullet_count = rx_data_.bullet_count;

          switch (rx_data_.mode) {
            case 0:
              state_.mode = GimbalMode::IDLE;
              break;
            case 1:
              state_.mode = GimbalMode::AUTO_AIM;
              break;
            case 2:
              state_.mode = GimbalMode::SMALL_BUFF;
              break;
            case 3:
              state_.mode = GimbalMode::BIG_BUFF;
              break;
            default:
              state_.mode = GimbalMode::IDLE;
              tools::logger()->warn("[DummyGimbal] Invalid rx mode: {}", rx_data_.mode);
              break;
          }
        }
        rx_cv_.notify_all();
      } catch (const serial::SerialException & e) {
        tools::logger()->warn("[DummyGimbal] SerialException in read_thread: {}", e.what());
        {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.io_errors++;
        }
        std::this_thread::sleep_for(50ms);
      } catch (const serial::IOException & e) {
        tools::logger()->warn("[DummyGimbal] IOException in read_thread: {}", e.what());
        {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.io_errors++;
        }
        std::this_thread::sleep_for(50ms);
      } catch (const std::exception & e) {
        tools::logger()->warn("[DummyGimbal] Unexpected exception in read_thread: {}", e.what());
        {
          std::lock_guard<std::mutex> lock(mutex_);
          stats_.io_errors++;
        }
        std::this_thread::sleep_for(50ms);
      }
    }

    tools::logger()->info("[DummyGimbal] read_thread stopped.");
  }

  std::string com_port_;
  serial::Serial serial_;
  std::thread thread_;
  std::atomic<bool> quit_{false};
  mutable std::mutex mutex_;
  std::condition_variable rx_cv_;
  GimbalToVision rx_data_{};
  GimbalState state_{};
  RxStats stats_{};
};

struct CliOptions
{
  std::string config_path;
  std::string port_override;
  int baudrate_override = 0;
  double rate_hz = 100.0;
  double duration_sec = 0.0;
  bool wait_rx = false;
  uint8_t mode = 1;
  float yaw = 0.10f;
  float yaw_vel = 0.20f;
  float yaw_acc = 0.30f;
  float pitch = -0.05f;
  float pitch_vel = 0.0f;
  float pitch_acc = 0.0f;
  float big_yaw_yaw = 0.0f;
  float big_yaw_pitch = 0.0f;
  bool show_help = false;
};

void print_usage(const char * prog)
{
  std::cout
    << "Usage: " << prog << " [config_path] [options]\n"
    << "\nOptions:\n"
    << "  --port <dev>           Serial device path (overrides YAML com_port)\n"
    << "  --baudrate <bps>       Serial baudrate > 0 (overrides YAML com_baudrate)\n"
    << "  --rate <hz>            TX frequency in Hz (default: 100.0)\n"
    << "  --duration <sec>       Run duration in seconds; <= 0 runs until Ctrl+C (default: 0.0)\n"
    << "  --wait-rx              Wait for first valid SP GimbalToVision frame before TX loop\n"
    << "  --mode <0|1|2|3>       VisionToGimbal mode (default: 1)\n"
    << "  --yaw <rad>            Fixed yaw command in rad (default: 0.10)\n"
    << "  --yaw-vel <rad/s>      Fixed yaw_vel command in rad/s (default: 0.20)\n"
    << "  --yaw-acc <rad/s^2>    Fixed yaw_acc command in rad/s^2 (default: 0.30)\n"
    << "  --pitch <rad>          Fixed pitch command in rad (default: -0.05)\n"
    << "  --pitch-vel <rad/s>    Fixed pitch_vel command in rad/s (default: 0.0)\n"
    << "  --pitch-acc <rad/s^2>  Fixed pitch_acc command in rad/s^2 (default: 0.0)\n"
    << "  --big-yaw-yaw <rad>    Fixed mode=3 big_yaw_yaw in rad (default: 0.0)\n"
    << "  --big-yaw-pitch <rad>  Fixed mode=3 big_yaw_pitch in rad (default: 0.0)\n"
    << "  -h, --help             Show this help message\n";
}

double parse_double(const std::string & flag, const std::string & val)
{
  size_t idx = 0;
  const double v = std::stod(val, &idx);
  if (idx != val.size() || !std::isfinite(v)) {
    throw std::invalid_argument("Invalid finite number for " + flag + ": " + val);
  }
  return v;
}

float parse_float(const std::string & flag, const std::string & val)
{
  size_t idx = 0;
  const float v = std::stof(val, &idx);
  if (idx != val.size() || !std::isfinite(v)) {
    throw std::invalid_argument("Invalid finite float for " + flag + ": " + val);
  }
  return v;
}

int parse_int(const std::string & flag, const std::string & val)
{
  size_t idx = 0;
  const int v = std::stoi(val, &idx);
  if (idx != val.size()) {
    throw std::invalid_argument("Invalid integer for " + flag + ": " + val);
  }
  return v;
}

CliOptions parse_args(int argc, char * argv[])
{
  CliOptions opts;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      opts.show_help = true;
      return opts;
    }
    if (arg == "--wait-rx") {
      opts.wait_rx = true;
      continue;
    }

    auto read_kv = [&](const std::string & key, std::string & out_val) -> bool {
      if (arg == key) {
        if (i + 1 >= argc) {
          throw std::invalid_argument("Missing value for argument: " + key);
        }
        out_val = argv[++i];
        return true;
      }
      const std::string prefix = key + "=";
      if (arg.rfind(prefix, 0) == 0) {
        out_val = arg.substr(prefix.size());
        return true;
      }
      return false;
    };

    std::string val;
    if (read_kv("--port", val)) {
      opts.port_override = val;
    } else if (read_kv("--baudrate", val)) {
      opts.baudrate_override = parse_int("--baudrate", val);
      if (opts.baudrate_override <= 0) {
        throw std::invalid_argument("--baudrate must be > 0");
      }
    } else if (read_kv("--rate", val)) {
      opts.rate_hz = parse_double("--rate", val);
    } else if (read_kv("--duration", val)) {
      opts.duration_sec = parse_double("--duration", val);
    } else if (read_kv("--mode", val)) {
      const int m = parse_int("--mode", val);
      if (m < 0 || m > 3) {
        throw std::invalid_argument("--mode must be 0, 1, 2, or 3");
      }
      opts.mode = static_cast<uint8_t>(m);
    } else if (read_kv("--yaw", val)) {
      opts.yaw = parse_float("--yaw", val);
    } else if (read_kv("--yaw-vel", val)) {
      opts.yaw_vel = parse_float("--yaw-vel", val);
    } else if (read_kv("--yaw-acc", val)) {
      opts.yaw_acc = parse_float("--yaw-acc", val);
    } else if (read_kv("--pitch", val)) {
      opts.pitch = parse_float("--pitch", val);
    } else if (read_kv("--pitch-vel", val)) {
      opts.pitch_vel = parse_float("--pitch-vel", val);
    } else if (read_kv("--pitch-acc", val)) {
      opts.pitch_acc = parse_float("--pitch-acc", val);
    } else if (read_kv("--big-yaw-yaw", val)) {
      opts.big_yaw_yaw = parse_float("--big-yaw-yaw", val);
    } else if (read_kv("--big-yaw-pitch", val)) {
      opts.big_yaw_pitch = parse_float("--big-yaw-pitch", val);
    } else if (!arg.empty() && arg[0] == '-') {
      throw std::invalid_argument("Unknown option: " + arg);
    } else if (opts.config_path.empty()) {
      opts.config_path = arg;
    } else {
      throw std::invalid_argument("Unexpected positional argument: " + arg);
    }
  }

  if (opts.rate_hz <= 0.0) {
    throw std::invalid_argument("--rate must be > 0");
  }
  return opts;
}

void log_summary(
  const char * tag, uint64_t tx_frames, uint64_t tx_errors, const GimbalDummyComm & comm)
{
  const auto st = comm.state();
  const auto rx = comm.stats();
  tools::logger()->info(
    "[{}] tx_frames={}, tx_errors={}, rx_valid={}, rx_crc_errors={}, rx_io_errors={}, rx_skipped_bytes={}",
    tag, tx_frames, tx_errors, rx.valid_frames, rx.crc_errors, rx.io_errors, rx.skipped_bytes);
  if (rx.valid_frames > 0) {
    tools::logger()->info(
      "[{}] latest_rx: mode={} ({}), q=[{:.3f}, {:.3f}, {:.3f}, {:.3f}], yaw={:.3f}, yaw_vel={:.3f}, pitch={:.3f}, pitch_vel={:.3f}, bullet_speed={:.2f}, bullet_count={}",
      tag, st.raw_mode, GimbalDummyComm::str(st.mode), st.q[0], st.q[1], st.q[2], st.q[3], st.yaw,
      st.yaw_vel, st.pitch, st.pitch_vel, st.bullet_speed, st.bullet_count);
  } else if (rx.skipped_bytes > 0) {
    tools::logger()->info(
      "[{}] rx_sample_hex=[{}]", tag,
      format_hex(rx.sample_skipped.data(), rx.sample_skipped.size()));
  }
}

}  // namespace dummy_comm

int main(int argc, char * argv[])
{
  dummy_comm::CliOptions opts;
  try {
    opts = dummy_comm::parse_args(argc, argv);
  } catch (const std::exception & e) {
    std::cerr << "Argument error: " << e.what() << "\n\n";
    dummy_comm::print_usage(argv[0]);
    return 1;
  }

  if (opts.show_help) {
    dummy_comm::print_usage(argv[0]);
    return 0;
  }

  if (opts.config_path.empty() && opts.port_override.empty()) {
    std::cerr << "Error: either <config_path> or --port <dev> must be provided.\n\n";
    dummy_comm::print_usage(argv[0]);
    return 1;
  }

  std::string com_port;
  int com_baudrate = 0;
  YAML::Node yaml;
  if (!opts.config_path.empty()) {
    yaml = tools::load(opts.config_path);
  }

  if (!opts.port_override.empty()) {
    com_port = opts.port_override;
  } else {
    com_port = tools::read<std::string>(yaml, "com_port");
    if (com_port.empty()) {
      tools::logger()->error("[DummyGimbal] Config 'com_port' in {} is empty.", opts.config_path);
      return 1;
    }
  }

  if (opts.baudrate_override > 0) {
    com_baudrate = opts.baudrate_override;
  } else if (!opts.config_path.empty()) {
    com_baudrate = tools::read<int>(yaml, "com_baudrate");
    if (com_baudrate <= 0) {
      tools::logger()->error("[DummyGimbal] Config 'com_baudrate' must be > 0, got: {}", com_baudrate);
      return 1;
    }
  } else {
    std::cerr << "Error: --baudrate <bps> is required when using --port without <config_path>.\n\n";
    dummy_comm::print_usage(argv[0]);
    return 1;
  }

  tools::Exiter exiter;

  try {
    dummy_comm::GimbalDummyComm comm(com_port, static_cast<uint32_t>(com_baudrate));

    const auto tx_frame = dummy_comm::build_tx_frame(
      opts.mode, opts.yaw, opts.yaw_vel, opts.yaw_acc, opts.pitch, opts.pitch_vel, opts.pitch_acc,
      opts.big_yaw_yaw, opts.big_yaw_pitch);
    const auto tx_hex = dummy_comm::format_hex(
      reinterpret_cast<const uint8_t *>(&tx_frame), sizeof(tx_frame));

    tools::logger()->info(
      "[DummyGimbal] Start port={}, baudrate={}, rate={:.1f}Hz, duration={:.2f}s, wait_rx={}",
      com_port, com_baudrate, opts.rate_hz, opts.duration_sec, opts.wait_rx);
    tools::logger()->info(
      "[DummyGimbal] Fixed VisionToGimbal ({}B): mode={}, yaw={:.3f}, yaw_vel={:.3f}, yaw_acc={:.3f}, pitch={:.3f}, pitch_vel={:.3f}, pitch_acc={:.3f}, big_yaw_yaw={:.3f}, big_yaw_pitch={:.3f}, crc16=0x{:04x}",
      sizeof(tx_frame), tx_frame.mode, tx_frame.yaw, tx_frame.yaw_vel, tx_frame.yaw_acc,
      tx_frame.pitch, tx_frame.pitch_vel, tx_frame.pitch_acc, tx_frame.big_yaw_yaw,
      tx_frame.big_yaw_pitch, tx_frame.crc16);
    tools::logger()->info("[DummyGimbal] TX frame hex: [{}]", tx_hex);

    const auto start_tp = std::chrono::steady_clock::now();
    const bool has_deadline = opts.duration_sec > 0.0;
    const auto deadline_tp =
      start_tp + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                   std::chrono::duration<double>(opts.duration_sec));

    if (opts.wait_rx) {
      tools::logger()->info("[DummyGimbal] Waiting for first valid SP GimbalToVision frame...");
      if (!comm.wait_first_rx(exiter, deadline_tp, has_deadline)) {
        tools::logger()->warn("[DummyGimbal] Stopped while waiting for first SP RX frame.");
        dummy_comm::log_summary("DummyGimbal", 0, 0, comm);
        return 0;
      }
      tools::logger()->info("[DummyGimbal] First valid SP GimbalToVision frame received.");
    }

    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / opts.rate_hz));
    auto next_tick = std::chrono::steady_clock::now();
    auto last_report = next_tick;

    uint64_t tx_frames = 0;
    uint64_t tx_errors = 0;

    while (!exiter.exit()) {
      const auto now = std::chrono::steady_clock::now();
      if (has_deadline && now >= deadline_tp) break;

      if (comm.send(tx_frame)) {
        tx_frames++;
      } else {
        tx_errors++;
      }

      if (now - last_report >= std::chrono::seconds(1)) {
        dummy_comm::log_summary("DummyGimbal", tx_frames, tx_errors, comm);
        last_report = now;
      }

      next_tick += period;
      const auto sleep_target =
        (has_deadline && next_tick > deadline_tp) ? deadline_tp : next_tick;
      std::this_thread::sleep_until(sleep_target);
    }

    const auto stop_frame =
      dummy_comm::build_tx_frame(0, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    if (comm.send(stop_frame)) {
      tx_frames++;
    } else {
      tx_errors++;
    }
    tools::logger()->info(
      "[DummyGimbal] Sent safe stop frame (mode=0, crc16=0x{:04x})", stop_frame.crc16);
    dummy_comm::log_summary("DummyGimbal FINAL", tx_frames, tx_errors, comm);
    if (tx_errors > 0) {
      comm.discard_output();
    }
    return 0;
  } catch (const std::exception & e) {
    tools::logger()->error("[DummyGimbal] Fatal error on port '{}': {}", com_port, e.what());
    return 1;
  }
}
