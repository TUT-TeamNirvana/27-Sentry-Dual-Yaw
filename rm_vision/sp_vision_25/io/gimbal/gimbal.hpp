#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <atomic>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <string>
#include <thread>
#include <utility>

#include "serial/serial.h"

namespace io
{
struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  float q[4];    // wxyz顺序
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;  // 子弹累计发送次数
  uint16_t crc16;
};

static_assert(sizeof(GimbalToVision) <= 64);

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};  // [0..1]   2B
  uint8_t mode = 0;              // [2]      1B: 0: 不控制, 1: 主自瞄控制不开火, 2: 主自瞄控制且开火, 3: 四路辅助搜寻(大Yaw相对角)
  float yaw = 0.0f;              // [3..6]   4B: 主自瞄世界系目标 yaw (rad)
  float yaw_vel = 0.0f;          // [7..10]  4B
  float yaw_acc = 0.0f;          // [11..14] 4B
  float pitch = 0.0f;            // [15..18] 4B: 主自瞄世界系目标 pitch (rad)
  float pitch_vel = 0.0f;        // [19..22] 4B
  float pitch_acc = 0.0f;        // [23..26] 4B
  float big_yaw_yaw = 0.0f;      // [27..30] 4B: 四路辅助大 Yaw 坐标系下目标 yaw (rad, 左正右负)
  float big_yaw_pitch = 0.0f;    // [31..34] 4B: 四路辅助大 Yaw 坐标系下目标 pitch (rad, 下正上负)
  uint16_t crc16 = 0;            // [35..36] 2B: CRC16 over bytes [0..34]
};

static_assert(sizeof(VisionToGimbal) == 37);
static_assert(sizeof(VisionToGimbal) <= 64);

enum class GimbalMode
{
  IDLE,        // 空闲
  AUTO_AIM,    // 自瞄
  SMALL_BUFF,  // 小符
  BIG_BUFF     // 大符
};

struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
};

class Gimbal
{
public:
  Gimbal(const std::string & config_path);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  bool is_stopped() const { return read_thread_stopped_.load(std::memory_order_acquire); }
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  void send(io::VisionToGimbal VisionToGimbal);

  void send_omni_search(bool active, float big_yaw_yaw, float big_yaw_pitch);

private:
  enum class ReadResult
  {
    kOk,
    kTimeout,
    kIoError
  };

  void forward_navigation();
  int navigation_fd_ = -1;
  serial::Serial serial_;
  std::string com_port_;
  uint32_t com_baudrate_ = 0;
  int reconnect_timeout_s_ = 0;  // 0 = retry until quit_, >0 = timeout before stopping read_thread

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  std::atomic<bool> read_thread_stopped_ = false;
  mutable std::mutex mutex_;
  mutable std::mutex serial_mutex_;

  GimbalToVision rx_data_{};
  VisionToGimbal tx_data_{};

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_{};

  std::mutex q_mutex_;
  std::condition_variable q_cv_;
  std::deque<std::pair<Eigen::Quaterniond, std::chrono::steady_clock::time_point>> q_buffer_;
  Eigen::Quaterniond last_valid_q_ = Eigen::Quaterniond::Identity();
  std::chrono::steady_clock::time_point last_valid_q_ts_{};
  bool has_valid_q_ = false;
  std::chrono::steady_clock::time_point last_tx_warn_ts_{};
  std::chrono::steady_clock::time_point last_q_timeout_warn_ts_{};

  void open_serial_locked();
  void send_locked_tx_data();
  ReadResult read_exact_or_timeout(uint8_t * buffer, size_t size, size_t & bytes_read);
  bool interruptible_sleep(std::chrono::milliseconds duration);
  void read_thread();
  bool reconnect(const std::string & reason);
};

}  // namespace io

#endif  // IO__GIMBAL_HPP