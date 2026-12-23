#include "gimbal.hpp"
#include "nv1.h"
#include <array>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <system_error>

#include <algorithm>
#include <cmath>
#include <cstddef>

#include "tools/crc.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/yaml.hpp"

namespace io
{
static_assert(offsetof(VisionToGimbal, big_yaw_yaw) == 27);
static_assert(offsetof(VisionToGimbal, big_yaw_pitch) == 31);
static_assert(offsetof(VisionToGimbal, crc16) == 35);

namespace
{
constexpr uint32_t kSerialTimeoutMs = 10;
constexpr auto kRxStaleModeIdleTimeout = std::chrono::milliseconds(100);
constexpr auto kRxStaleReopenInitialTimeout = std::chrono::milliseconds(500);
constexpr auto kRxStaleReopenMaxTimeout = std::chrono::milliseconds(2000);
constexpr int kMaxConsecutiveCrcErrors = 10;
constexpr auto kQWaitTimeout = std::chrono::milliseconds(20);
constexpr size_t kMaxQBufferSize = 1000;
constexpr auto kReconnectLogInterval = std::chrono::seconds(5);

void sanitize_tx_packet(VisionToGimbal & pkt)
{
  const bool floats_ok = std::isfinite(pkt.yaw) && std::isfinite(pkt.yaw_vel) &&
                         std::isfinite(pkt.yaw_acc) && std::isfinite(pkt.pitch) &&
                         std::isfinite(pkt.pitch_vel) && std::isfinite(pkt.pitch_acc) &&
                         std::isfinite(pkt.big_yaw_yaw) && std::isfinite(pkt.big_yaw_pitch);
  const bool mode_ok = pkt.mode <= 3;
  if (!floats_ok || !mode_ok) {
    tools::logger()->error(
      "[Gimbal] Invalid VisionToGimbal payload (mode={}, finite={}), forcing fail-safe mode=0",
      pkt.mode, floats_ok);
    pkt.mode = 0;
    pkt.yaw = 0.0f;
    pkt.yaw_vel = 0.0f;
    pkt.yaw_acc = 0.0f;
    pkt.pitch = 0.0f;
    pkt.pitch_vel = 0.0f;
    pkt.pitch_acc = 0.0f;
    pkt.big_yaw_yaw = 0.0f;
    pkt.big_yaw_pitch = 0.0f;
  }
}
}  // namespace

Gimbal::Gimbal(const std::string & config_path)
{
  auto yaml = tools::load(config_path);
  com_port_ = tools::read<std::string>(yaml, "com_port");
  const int baud_int = tools::read<int>(yaml, "com_baudrate");
  if (com_port_.empty()) {
    tools::logger()->error("[Gimbal] com_port must not be empty");
    exit(1);
  }
  if (baud_int <= 0) {
    tools::logger()->error("[Gimbal] Invalid com_baudrate: {}", baud_int);
    exit(1);
  }
  com_baudrate_ = static_cast<uint32_t>(baud_int);

  if (const auto timeout_node = yaml["serial_reconnect_timeout_s"];
      timeout_node && timeout_node.IsDefined() && !timeout_node.IsNull()) {
    try {
      reconnect_timeout_s_ = timeout_node.as<int>();
    } catch (const std::exception & e) {
      tools::logger()->error("[Gimbal] Invalid serial_reconnect_timeout_s: {}", e.what());
      exit(1);
    }
    if (reconnect_timeout_s_ < 0) {
      tools::logger()->error(
        "[Gimbal] serial_reconnect_timeout_s must be >= 0, got: {}", reconnect_timeout_s_);
      exit(1);
    }
  } else {
    reconnect_timeout_s_ = 0;
  }

  try {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    open_serial_locked();
    tools::logger()->info(
      "[Gimbal] Opened serial {} @ {} bps (reconnect_timeout={}s, 0=until_exit).", com_port_,
      com_baudrate_, reconnect_timeout_s_);
  } catch (const std::exception & e) {
    tools::logger()->error("[Gimbal] Failed to open serial: {}", e.what());
    exit(1);
  }

  const auto name = yaml["navigation_socket"].as<std::string>("");
  if (!name.empty()) {
    sockaddr_un address{};
    address.sun_family = AF_UNIX;
    if (name.size() >= sizeof address.sun_path || name.find(char(0)) != std::string::npos)
      throw std::invalid_argument("invalid navigation_socket");
    memcpy(address.sun_path + 1, name.data(), name.size());
    const int fd = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    const int enable = 1;
    if (fd < 0 || bind(fd, reinterpret_cast<sockaddr *>(&address),
                       offsetof(sockaddr_un, sun_path) + 1 + name.size()) < 0 ||
        setsockopt(fd, SOL_SOCKET, SO_PASSCRED, &enable, sizeof enable) < 0) {
      const int error = errno;
      if (fd >= 0) close(fd);
      throw std::system_error(error, std::generic_category(), "NV1 socket");
    }
    navigation_fd_ = fd;
    tools::logger()->info("[NV1] enabled on @{}", name);
  }
  thread_ = std::thread(&Gimbal::read_thread, this);

  {
    std::unique_lock<std::mutex> lock(q_mutex_);
    while (!has_valid_q_ && !quit_.load(std::memory_order_acquire) &&
           !read_thread_stopped_.load(std::memory_order_acquire)) {
      if (!q_cv_.wait_for(lock, std::chrono::seconds(2), [this] {
            return has_valid_q_ || quit_.load(std::memory_order_acquire) ||
                   read_thread_stopped_.load(std::memory_order_acquire);
          })) {
        tools::logger()->warn("[Gimbal] Waiting for first valid q on {}...", com_port_);
      }
    }
    if (!has_valid_q_) {
      tools::logger()->error("[Gimbal] Serial read_thread exited before receiving valid q");
      exit(1);
    }
  }
  tools::logger()->info("[Gimbal] First q received.");
}

Gimbal::~Gimbal()
{
  quit_.store(true, std::memory_order_release);
  q_cv_.notify_all();
  if (thread_.joinable()) thread_.join();
  if (navigation_fd_ >= 0) close(navigation_fd_);
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (serial_.isOpen()) {
    try {
      serial_.close();
    } catch (...) {
    }
  }
}

// Only the existing serial owner writes NV1. Poll once per validated feedback frame.
void Gimbal::forward_navigation()
{
  std::array<uint8_t, NV1_BODY> latest{};
  bool ready = false;
  // Bounded drain. On overload discard the batch rather than submit an old command.
  for (int i = 0; i < 16; ++i) {
    std::array<uint8_t, NV1_BODY> input{};
    iovec io{input.data(), input.size()};
    alignas(cmsghdr) char control[CMSG_SPACE(sizeof(ucred))]{};
    msghdr msg{};
    msg.msg_iov = &io;
    msg.msg_iovlen = 1;
    msg.msg_control = control;
    msg.msg_controllen = sizeof control;
    const auto size = recvmsg(navigation_fd_, &msg, MSG_TRUNC | MSG_DONTWAIT);
    if (size < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;
      tools::logger()->error("[NV1] recvmsg failed: {}", strerror(errno));
      return;
    }
    if (i == 15) {
      tools::logger()->warn("[NV1] input overload; discarded batch");
      return;
    }
    const auto * hdr = CMSG_FIRSTHDR(&msg);
    if (!hdr || hdr->cmsg_level != SOL_SOCKET || hdr->cmsg_type != SCM_CREDENTIALS ||
        hdr->cmsg_len != CMSG_LEN(sizeof(ucred))) continue;
    ucred peer{};
    memcpy(&peer, CMSG_DATA(hdr), sizeof peer);
    if (peer.uid != geteuid()) continue;
    ready = size == static_cast<ssize_t>(input.size());
    if (ready) latest = input;
    else tools::logger()->warn("[NV1] malformed local command length");
  }
  if (!ready) return;
  std::lock_guard<std::mutex> lock(serial_mutex_);
  if (!serial_.isOpen()) return;
  const auto now = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  Nv1Command cmd{};
  if (!nv1_decode(latest.data(), &cmd) ||
      (cmd.valid && (now < 0 || uint64_t(now) < cmd.stamp_ns || uint64_t(now) >= cmd.expires_ns))) {
    tools::logger()->warn("[NV1] invalid, expired or future local command");
    return;
  }
  std::array<uint8_t, NV1_SIZE> bytes{};
  memcpy(bytes.data(), latest.data(), NV1_BODY);
  const uint16_t crc = tools::get_crc16(bytes.data(), NV1_BODY);
  memcpy(bytes.data() + NV1_BODY, &crc, sizeof crc);
  try {
    if (serial_.write(bytes.data(), bytes.size()) != bytes.size()) {
      tools::logger()->error("[NV1] short serial write");
      return;
    }
  } catch (const std::exception & e) {
    tools::logger()->error("[NV1] serial write failed: {}", e.what());
  }
}

void Gimbal::open_serial_locked()
{
  serial_.setPort(com_port_);
  serial_.setBaudrate(com_baudrate_);
  auto timeout = serial::Timeout::simpleTimeout(kSerialTimeoutMs);
  serial_.setTimeout(timeout);
  serial_.open();
  serial_.flushInput();
}

GimbalMode Gimbal::mode() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return mode_;
}

GimbalState Gimbal::state() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return state_;
}

std::string Gimbal::str(GimbalMode mode) const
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

Eigen::Quaterniond Gimbal::q(std::chrono::steady_clock::time_point t)
{
  std::unique_lock<std::mutex> lock(q_mutex_);
  q_cv_.wait_for(lock, kQWaitTimeout, [this, t] {
    return quit_.load(std::memory_order_acquire) ||
           (!q_buffer_.empty() && q_buffer_.back().second >= t);
  });

  if (q_buffer_.empty()) {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_q_timeout_warn_ts_ >= kReconnectLogInterval) {
      last_q_timeout_warn_ts_ = now;
      const double stale_ms =
        has_valid_q_
          ? std::chrono::duration<double, std::milli>(now - last_valid_q_ts_).count()
          : -1.0;
      tools::logger()->warn(
        "[Gimbal] q(t) wait timed out (20ms, buffer empty); returning last valid q (age={:.1f}ms)",
        stale_ms);
    }
    return last_valid_q_;
  }

  while (q_buffer_.size() >= 2 && q_buffer_[1].second < t) {
    q_buffer_.pop_front();
  }

  if (t <= q_buffer_.front().second) {
    return q_buffer_.front().first;
  }

  if (q_buffer_.size() >= 2 && t <= q_buffer_[1].second) {
    const auto & [q_a, t_a] = q_buffer_[0];
    const auto & [q_b, t_b] = q_buffer_[1];
    const double t_ab = tools::delta_time(t_b, t_a);
    if (t_ab <= 1e-6) {
      return q_b;
    }
    const double k = std::clamp(tools::delta_time(t, t_a) / t_ab, 0.0, 1.0);
    return q_a.slerp(k, q_b).normalized();
  }

  const auto now = std::chrono::steady_clock::now();
  if (now - last_q_timeout_warn_ts_ >= std::chrono::milliseconds(500)) {
    last_q_timeout_warn_ts_ = now;
    const double stale_ms =
      std::chrono::duration<double, std::milli>(now - q_buffer_.back().second).count();
    tools::logger()->warn(
      "[Gimbal] q(t) wait timed out (20ms); returning latest q (age={:.1f}ms)", stale_ms);
  }
  return q_buffer_.back().first;
}

void Gimbal::send_locked_tx_data()
{
  sanitize_tx_packet(tx_data_);
  tx_data_.crc16 = tools::get_crc16(
    reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_) - sizeof(tx_data_.crc16));

  if (!serial_.isOpen()) {
    const bool stopped = read_thread_stopped_.load(std::memory_order_acquire);
    const auto warn_interval =
      stopped ? std::chrono::seconds(5) : std::chrono::seconds(1);
    const auto now = std::chrono::steady_clock::now();
    if (now - last_tx_warn_ts_ >= warn_interval) {
      last_tx_warn_ts_ = now;
      tools::logger()->warn(
        "[Gimbal] Skipping send: serial port is closed ({})",
        stopped ? "read_thread stopped" : "reconnecting");
    }
    return;
  }

  try {
    serial_.write(reinterpret_cast<uint8_t *>(&tx_data_), sizeof(tx_data_));
  } catch (const std::exception & e) {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_tx_warn_ts_ >= std::chrono::seconds(1)) {
      last_tx_warn_ts_ = now;
      tools::logger()->warn("[Gimbal] Failed to write serial: {}", e.what());
    }
  }
}

void Gimbal::send(io::VisionToGimbal VisionToGimbal)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  tx_data_.head[0] = 'S';
  tx_data_.head[1] = 'P';
  tx_data_.mode = VisionToGimbal.mode;
  tx_data_.yaw = VisionToGimbal.yaw;
  tx_data_.yaw_vel = VisionToGimbal.yaw_vel;
  tx_data_.yaw_acc = VisionToGimbal.yaw_acc;
  tx_data_.pitch = VisionToGimbal.pitch;
  tx_data_.pitch_vel = VisionToGimbal.pitch_vel;
  tx_data_.pitch_acc = VisionToGimbal.pitch_acc;
  tx_data_.big_yaw_yaw = VisionToGimbal.big_yaw_yaw;
  tx_data_.big_yaw_pitch = VisionToGimbal.big_yaw_pitch;
  send_locked_tx_data();
}

void Gimbal::send(
  bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
  float pitch_acc)
{
  std::lock_guard<std::mutex> lock(serial_mutex_);
  tx_data_.head[0] = 'S';
  tx_data_.head[1] = 'P';
  tx_data_.mode = control ? (fire ? 2 : 1) : 0;
  tx_data_.yaw = yaw;
  tx_data_.yaw_vel = yaw_vel;
  tx_data_.yaw_acc = yaw_acc;
  tx_data_.pitch = pitch;
  tx_data_.pitch_vel = pitch_vel;
  tx_data_.pitch_acc = pitch_acc;
  tx_data_.big_yaw_yaw = 0.0f;
  tx_data_.big_yaw_pitch = 0.0f;
  send_locked_tx_data();
}

void Gimbal::send_omni_search(bool active, float big_yaw_yaw, float big_yaw_pitch)
{
  VisionToGimbal pkt;
  pkt.mode = active ? 3 : 0;
  pkt.big_yaw_yaw = active ? big_yaw_yaw : 0.0f;
  pkt.big_yaw_pitch = active ? big_yaw_pitch : 0.0f;
  send(pkt);
}

Gimbal::ReadResult Gimbal::read_exact_or_timeout(
  uint8_t * buffer, size_t size, size_t & bytes_read)
{
  bytes_read = 0;
  while (bytes_read < size && !quit_.load(std::memory_order_acquire)) {
    try {
      const size_t n = serial_.read(buffer + bytes_read, size - bytes_read);
      if (n == 0) {
        return ReadResult::kTimeout;
      }
      bytes_read += n;
    } catch (const std::exception & e) {
      tools::logger()->warn("[Gimbal] Serial read exception: {}", e.what());
      return ReadResult::kIoError;
    }
  }
  return (bytes_read == size) ? ReadResult::kOk : ReadResult::kTimeout;
}

bool Gimbal::interruptible_sleep(std::chrono::milliseconds duration)
{
  const auto deadline = std::chrono::steady_clock::now() + duration;
  while (!quit_.load(std::memory_order_acquire)) {
    const auto now = std::chrono::steady_clock::now();
    if (now >= deadline) return true;
    const auto slice = std::min(
      std::chrono::milliseconds(10),
      std::chrono::duration_cast<std::chrono::milliseconds>(deadline - now));
    std::this_thread::sleep_for(slice);
  }
  return false;
}

void Gimbal::read_thread()
{
  tools::logger()->info("[Gimbal] read_thread started.");
  auto last_valid_rx = std::chrono::steady_clock::now();
  auto last_stale_reopen = last_valid_rx;
  auto stale_reopen_backoff = kRxStaleReopenInitialTimeout;
  bool rx_stale_idle_logged = false;
  int consecutive_crc_errors = 0;
  bool bullet_info_logged = false;
  float last_logged_bullet_speed = 0.0f;
  uint16_t last_logged_bullet_count = 0;

  auto handle_reconnect = [&](const std::string & reason) -> bool {
    if (!reconnect(reason)) {
      return false;
    }
    const auto now = std::chrono::steady_clock::now();
    last_valid_rx = now;
    last_stale_reopen = now;
    stale_reopen_backoff = kRxStaleReopenInitialTimeout;
    rx_stale_idle_logged = false;
    consecutive_crc_errors = 0;
    bullet_info_logged = false;
    return true;
  };

  auto handle_rx_stale = [&]() -> bool {
    const auto now = std::chrono::steady_clock::now();
    if (now - last_valid_rx <= kRxStaleModeIdleTimeout) {
      return true;
    }

    {
      std::lock_guard<std::mutex> lock(mutex_);
      mode_ = GimbalMode::IDLE;
    }
    if (!rx_stale_idle_logged) {
      rx_stale_idle_logged = true;
      tools::logger()->warn(
        "[Gimbal] No valid frame for >{}ms; forcing mode=IDLE (waiting for MCU frames).",
        kRxStaleModeIdleTimeout.count());
    }

    if (now - last_stale_reopen >= stale_reopen_backoff) {
      if (!reconnect("no valid frame (stale RX)")) {
        return false;
      }
      last_stale_reopen = std::chrono::steady_clock::now();
      stale_reopen_backoff = std::min(stale_reopen_backoff * 2, kRxStaleReopenMaxTimeout);
      consecutive_crc_errors = 0;
    }
    return true;
  };

  while (!quit_.load(std::memory_order_acquire)) {
    uint8_t b = 0;
    size_t n = 0;
    const auto res1 = read_exact_or_timeout(&b, 1, n);
    if (quit_.load(std::memory_order_acquire)) break;
    if (res1 == ReadResult::kIoError) {
      if (!handle_reconnect("read error")) break;
      continue;
    }
    if (res1 == ReadResult::kTimeout) {
      if (!handle_rx_stale()) break;
      continue;
    }
    if (b != 'S') continue;

    // Loop on consecutive 'S' so byte patterns like 'S','S','P' still sync cleanly.
    bool matched_header = false;
    bool io_failed = false;
    bool stale_timeout = false;
    while (!quit_.load(std::memory_order_acquire)) {
      uint8_t b2 = 0;
      const auto res2 = read_exact_or_timeout(&b2, 1, n);
      if (quit_.load(std::memory_order_acquire)) break;
      if (res2 == ReadResult::kIoError) {
        io_failed = true;
        break;
      }
      if (res2 == ReadResult::kTimeout) {
        if (std::chrono::steady_clock::now() - last_valid_rx > kRxStaleModeIdleTimeout) {
          stale_timeout = true;
        }
        break;
      }
      if (b2 == 'P') {
        matched_header = true;
        break;
      }
      if (b2 != 'S') {
        break;
      }
    }
    if (quit_.load(std::memory_order_acquire)) break;
    if (io_failed) {
      if (!handle_reconnect("read error during header sync")) break;
      continue;
    }
    if (stale_timeout) {
      if (!handle_rx_stale()) break;
      continue;
    }
    if (!matched_header) continue;

    const auto t = std::chrono::steady_clock::now();
    rx_data_.head[0] = 'S';
    rx_data_.head[1] = 'P';

    size_t body_read = 0;
    const auto body_res = read_exact_or_timeout(
      reinterpret_cast<uint8_t *>(&rx_data_) + sizeof(rx_data_.head),
      sizeof(rx_data_) - sizeof(rx_data_.head), body_read);
    if (quit_.load(std::memory_order_acquire)) break;
    if (body_res == ReadResult::kIoError) {
      if (!handle_reconnect("read error during frame body")) break;
      continue;
    }
    if (body_res != ReadResult::kOk) {
      if (!handle_rx_stale()) break;
      continue;
    }

    if (!tools::check_crc16(reinterpret_cast<uint8_t *>(&rx_data_), sizeof(rx_data_))) {
      ++consecutive_crc_errors;
      tools::logger()->warn(
        "[Gimbal] CRC16 check failed (consecutive={}/{}).", consecutive_crc_errors,
        kMaxConsecutiveCrcErrors);
      if (consecutive_crc_errors >= kMaxConsecutiveCrcErrors) {
        if (!handle_reconnect("consecutive CRC16 failures")) break;
      }
      continue;
    }

    const bool q_finite = std::isfinite(rx_data_.q[0]) && std::isfinite(rx_data_.q[1]) &&
                          std::isfinite(rx_data_.q[2]) && std::isfinite(rx_data_.q[3]);
    Eigen::Quaterniond q(rx_data_.q[0], rx_data_.q[1], rx_data_.q[2], rx_data_.q[3]);
    const double q_norm = q.norm();
    if (!q_finite || q_norm <= 1e-6) {
      ++consecutive_crc_errors;
      tools::logger()->warn(
        "[Gimbal] Invalid quaternion in valid-CRC frame (finite={}, norm={:.6f})", q_finite,
        q_norm);
      if (consecutive_crc_errors >= kMaxConsecutiveCrcErrors) {
        if (!handle_reconnect("consecutive invalid quaternions")) break;
      }
      continue;
    }
    q.normalize();

    consecutive_crc_errors = 0;
    last_valid_rx = t;
    last_stale_reopen = t;
    stale_reopen_backoff = kRxStaleReopenInitialTimeout;
    rx_stale_idle_logged = false;

    {
      std::lock_guard<std::mutex> lock(q_mutex_);
      while (q_buffer_.size() >= kMaxQBufferSize) {
        q_buffer_.pop_front();
      }
      q_buffer_.emplace_back(q, t);
      last_valid_q_ = q;
      last_valid_q_ts_ = t;
      has_valid_q_ = true;
    }
    q_cv_.notify_all();

    if (navigation_fd_ >= 0) forward_navigation();

    const float rx_bullet_speed = rx_data_.bullet_speed;
    const uint16_t rx_bullet_count = rx_data_.bullet_count;

    {
      std::lock_guard<std::mutex> lock(mutex_);

      state_.yaw = rx_data_.yaw;
      state_.yaw_vel = rx_data_.yaw_vel;
      state_.pitch = rx_data_.pitch;
      state_.pitch_vel = rx_data_.pitch_vel;
      state_.bullet_speed = rx_bullet_speed;
      state_.bullet_count = rx_bullet_count;

      switch (rx_data_.mode) {
        case 0:
          mode_ = GimbalMode::IDLE;
          break;
        case 1:
          mode_ = GimbalMode::AUTO_AIM;
          break;
        case 2:
          mode_ = GimbalMode::SMALL_BUFF;
          break;
        case 3:
          mode_ = GimbalMode::BIG_BUFF;
          break;
        default:
          mode_ = GimbalMode::IDLE;
          tools::logger()->warn("[Gimbal] Invalid mode: {}", rx_data_.mode);
          break;
      }
    }

    const bool bullet_changed =
      !bullet_info_logged ||
      (std::isfinite(rx_bullet_speed) != std::isfinite(last_logged_bullet_speed)) ||
      (std::isfinite(rx_bullet_speed) &&
       std::fabs(rx_bullet_speed - last_logged_bullet_speed) > 1e-3f) ||
      rx_bullet_count != last_logged_bullet_count;
    if (bullet_changed) {
      bullet_info_logged = true;
      last_logged_bullet_speed = rx_bullet_speed;
      last_logged_bullet_count = rx_bullet_count;
      if (!std::isfinite(rx_bullet_speed) || rx_bullet_speed < 10.0f || rx_bullet_speed > 25.0f) {
        tools::logger()->warn(
          "[Gimbal] RX bullet_speed={:.2f} m/s (out of [10, 25], planner uses default_bullet_speed), bullet_count={}",
          rx_bullet_speed, rx_bullet_count);
      } else {
        tools::logger()->info(
          "[Gimbal] RX bullet_speed={:.2f} m/s, bullet_count={}", rx_bullet_speed, rx_bullet_count);
      }
    }
  }

  read_thread_stopped_.store(true, std::memory_order_release);
  q_cv_.notify_all();
  tools::logger()->info("[Gimbal] read_thread stopped.");
}

bool Gimbal::reconnect(const std::string & reason)
{
  tools::logger()->warn("[Gimbal] Reconnecting serial ({})...", reason);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    mode_ = GimbalMode::IDLE;
  }
  {
    std::lock_guard<std::mutex> lock(q_mutex_);
    q_buffer_.clear();
  }
  {
    std::lock_guard<std::mutex> lock(serial_mutex_);
    if (serial_.isOpen()) {
      try {
        serial_.close();
      } catch (...) {
      }
    }
  }

  const auto start_ts = std::chrono::steady_clock::now();
  const auto timeout = std::chrono::seconds(reconnect_timeout_s_);
  auto last_fail_log_ts = std::chrono::steady_clock::time_point{};
  int attempt = 0;

  while (!quit_.load(std::memory_order_acquire)) {
    const auto now_before_sleep = std::chrono::steady_clock::now();
    if (reconnect_timeout_s_ > 0 && now_before_sleep - start_ts >= timeout) {
      break;
    }

    ++attempt;
    auto backoff = (attempt == 1)
                     ? std::chrono::milliseconds(100)
                     : ((attempt == 2)
                          ? std::chrono::milliseconds(200)
                          : ((attempt == 3) ? std::chrono::milliseconds(500)
                                            : std::chrono::milliseconds(1000)));
    if (reconnect_timeout_s_ > 0) {
      const auto remaining = std::chrono::duration_cast<std::chrono::milliseconds>(
        timeout - (now_before_sleep - start_ts));
      if (remaining <= std::chrono::milliseconds(0)) {
        break;
      }
      backoff = std::min(backoff, remaining);
    }

    if (!interruptible_sleep(backoff)) {
      return false;
    }

    try {
      std::lock_guard<std::mutex> lock(serial_mutex_);
      open_serial_locked();
      const double elapsed_s = std::chrono::duration<double>(
                                 std::chrono::steady_clock::now() - start_ts)
                                 .count();
      tools::logger()->info(
        "[Gimbal] Reconnected serial successfully (attempt {}, offline {:.2f}s).", attempt,
        elapsed_s);
      return true;
    } catch (const std::exception & e) {
      const auto now = std::chrono::steady_clock::now();
      const double elapsed_s = std::chrono::duration<double>(now - start_ts).count();
      if (attempt == 1 || now - last_fail_log_ts >= kReconnectLogInterval) {
        last_fail_log_ts = now;
        tools::logger()->warn(
          "[Gimbal] Reconnect attempt {} ({:.1f}s elapsed) failed: {}", attempt, elapsed_s,
          e.what());
      }
      if (reconnect_timeout_s_ > 0 && now - start_ts >= timeout) {
        break;
      }
    }
  }

  if (!quit_.load(std::memory_order_acquire)) {
    const double elapsed_s = std::chrono::duration<double>(
                               std::chrono::steady_clock::now() - start_ts)
                               .count();
    tools::logger()->error(
      "[Gimbal] Reconnect timed out after {:.1f}s ({} attempts); stopping read_thread (mode=IDLE).",
      elapsed_s, attempt);
  }
  return false;
}

}  // namespace io