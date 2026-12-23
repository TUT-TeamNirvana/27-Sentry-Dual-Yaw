#include "src/rk3588_main_auto_aim.hpp"

#include <arpa/inet.h>
#include <fmt/core.h>
#include <sys/socket.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core/utility.hpp>
#include <opencv2/opencv.hpp>

#include "io/gimbal/gimbal.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

namespace
{
const std::string keys =
  "{help h usage ? |               | 输出命令行参数说明                     }"
  "{host           | 192.168.8.157 | PlotJuggler UDP目标IP                }"
  "{port           | 9870          | PlotJuggler UDP端口                  }"
  "{duration       | 25            | 采集时长(s)，最多600s                }"
  "{output         |               | 原始JSONL输出路径(必填)              }"
  "{allow-fire     | false         | 允许实际下发开火指令(默认false安全模式) }"
  "{@config-path   |               | yaml配置文件路径                     }";

double finite_or(double v, double fallback = 0.0)
{
  return std::isfinite(v) ? v : fallback;
}

class UdpJsonSender
{
public:
  UdpJsonSender(const std::string & host, int port)
  {
    if (port <= 0 || port > 65535) {
      throw std::invalid_argument("Invalid UDP port: " + std::to_string(port));
    }
    sock_ = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (sock_ < 0) {
      throw std::runtime_error("Failed to create UDP socket");
    }
    dst_.sin_family = AF_INET;
    dst_.sin_port = ::htons(static_cast<uint16_t>(port));
    if (::inet_pton(AF_INET, host.c_str(), &dst_.sin_addr) != 1) {
      ::close(sock_);
      sock_ = -1;
      throw std::invalid_argument("Invalid IPv4 host: " + host);
    }
  }

  ~UdpJsonSender()
  {
    if (sock_ >= 0) ::close(sock_);
  }

  void send(const std::string & payload) const
  {
    ::sendto(
      sock_, payload.data(), payload.size(), 0, reinterpret_cast<const sockaddr *>(&dst_),
      sizeof(dst_));
  }

private:
  int sock_ = -1;
  sockaddr_in dst_{};
};

std::vector<int> read_cpu_list(const YAML::Node & yaml)
{
  std::vector<int> cpus;
  const auto node = yaml["main_thread_cpu"];
  if (!node || !node.IsDefined() || node.IsNull()) return cpus;
  if (node.IsScalar()) {
    const int c = node.as<int>();
    if (c >= 0) cpus.push_back(c);
  } else if (node.IsSequence()) {
    cpus = node.as<std::vector<int>>();
  }
  return cpus;
}

void pin_current_thread(const std::vector<int> & cpu_cores, const char * label)
{
  if (cpu_cores.empty()) return;
#ifdef __linux__
  cpu_set_t set;
  CPU_ZERO(&set);
  std::string cpu_list;
  for (size_t i = 0; i < cpu_cores.size(); ++i) {
    if (cpu_cores[i] < 0) continue;
    CPU_SET(cpu_cores[i], &set);
    if (!cpu_list.empty()) cpu_list += ",";
    cpu_list += std::to_string(cpu_cores[i]);
  }
  if (cpu_list.empty()) return;
  const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  if (rc != 0) {
    throw std::runtime_error(
      std::string("Failed to pin ") + label + " thread to CPU [" + cpu_list +
      "], err=" + std::to_string(rc));
  }
  tools::logger()->info("[auto_aim_feedback] Pinned {} thread to CPU [{}].", label, cpu_list);
#else
  (void)label;
#endif
}

struct TargetSnapshot
{
  std::optional<auto_aim::Target> target;
  std::chrono::steady_clock::time_point img_t{};
};

struct WorkerGuard
{
  std::atomic<bool> & quit;
  std::thread worker;
  ~WorkerGuard()
  {
    quit.store(true, std::memory_order_release);
    if (worker.joinable()) worker.join();
  }
};
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  const auto config_path = cli.get<std::string>("@config-path");
  const auto host = cli.get<std::string>("host");
  const int port = cli.get<int>("port");
  const double duration = cli.get<double>("duration");
  const auto output = cli.get<std::string>("output");
  const bool allow_fire = cli.get<bool>("allow-fire");

  if (!cli.check() || !std::isfinite(duration) || duration <= 0.0 || duration > 600.0 ||
      output.empty()) {
    throw std::invalid_argument("Require duration in (0, 600] and --output path");
  }

  const YAML::Node yaml = YAML::LoadFile(config_path);
  sp_rk3588::MainAutoAimModule::validate_config(yaml, config_path, "gimbal");
  const auto main_thread_cpus = read_cpu_list(yaml);
  double control_rate_hz = 200.0;
  if (yaml["control_rate_hz"] && yaml["control_rate_hz"].IsDefined() &&
      !yaml["control_rate_hz"].IsNull()) {
    control_rate_hz = yaml["control_rate_hz"].as<double>();
  }
  if (!std::isfinite(control_rate_hz) || control_rate_hz < 10.0 || control_rate_hz > 500.0) {
    throw std::invalid_argument("Invalid control_rate_hz");
  }

  std::ofstream record(output);
  if (!record) {
    throw std::runtime_error("Cannot open output: " + output);
  }

  tools::Exiter exiter;
  UdpJsonSender plotter(host, port);

  pin_current_thread(main_thread_cpus, "main/daheng/comms");

  io::Gimbal gimbal(config_path);
  sp_rk3588::MainAutoAimModule main_mod(config_path, "gimbal", true);
  if (!main_thread_cpus.empty()) {
    cv::parallel_for_(cv::Range(0, 64), [](const cv::Range &) {});
  }

  tools::ThreadSafeQueue<TargetSnapshot, true> target_queue(1);
  target_queue.push(TargetSnapshot{std::nullopt, std::chrono::steady_clock::time_point{}});

  std::mutex log_mutex;
  std::atomic<bool> io_failed{false};
  std::atomic<bool> quit_plan{false};
  std::atomic<bool> planner_active{false};
  const auto t0 = std::chrono::steady_clock::now();

  const auto write_jsonl = [&](const std::string & line) {
    std::lock_guard<std::mutex> lock(log_mutex);
    record << line << '\n';
    if (!record) io_failed.store(true, std::memory_order_release);
  };

  tools::logger()->info(
    "[auto_aim_feedback] Started (allow_fire={}, duration={:.1f}s, rate={:.1f}Hz, udp={}:{}, output={})",
    allow_fire, duration, control_rate_hz, host, port, output);

  const auto period =
    std::chrono::microseconds(std::max<int64_t>(1000, std::llround(1e6 / control_rate_hz)));
  const int log_div = (control_rate_hz >= 150.0) ? 2 : 1;

  WorkerGuard guard{quit_plan, {}};
  guard.worker = std::thread([&]() {
    pin_current_thread(main_thread_cpus, "mpc-control");
    auto next_tick = std::chrono::steady_clock::now();
    uint64_t tick = 0;
    while (!quit_plan.load(std::memory_order_acquire)) {
      if (planner_active.load(std::memory_order_acquire) && !target_queue.empty()) {
        const auto loop_now = std::chrono::steady_clock::now();
        const auto snap = target_queue.front();
        const auto gs = gimbal.state();
        const auto mode = gimbal.mode();
        const auto plan = main_mod.plan(snap.target, gs.bullet_speed);
        const bool control = (mode == io::GimbalMode::AUTO_AIM) && plan.control;
        const bool cmd_fire = allow_fire && control && plan.fire;

        if (control) {
          gimbal.send(
            true, cmd_fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
            plan.pitch_acc);
        } else {
          gimbal.send(false, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
        }

        if ((++tick % static_cast<uint64_t>(log_div)) == 0) {
          const bool has_target = snap.target.has_value();
          double target_age_ms = 0.0;
          double ekf_vx = 0.0;
          double ekf_vy = 0.0;
          double ekf_vz = 0.0;
          double ekf_w = 0.0;
          double ekf_speed = 0.0;
          double ekf_inn_yaw = 0.0;
          double ekf_inn_pitch = 0.0;
          double ekf_inn_dist = 0.0;
          double ekf_inn_angle = 0.0;
          double ekf_prior_nis = 0.0;
          double ekf_fading_factor = 1.0;
          double ekf_q_scale = 1.0;
          double ekf_angle_r_scale_dist = 1.0;
          double ekf_angle_r_scale_yaw = 1.0;
          int ekf_gate_rejected = 0;
          int ekf_deadlock_released = 0;
          if (has_target) {
            if (snap.img_t.time_since_epoch().count() > 0) {
              target_age_ms = finite_or(tools::delta_time(loop_now, snap.img_t) * 1000.0);
            }
            const auto x = snap.target->ekf_x();
            if (x.size() >= 8) {
              ekf_vx = finite_or(x[1]);
              ekf_vy = finite_or(x[3]);
              ekf_vz = finite_or(x[5]);
              ekf_w = finite_or(x[7]);
              ekf_speed = finite_or(std::hypot(x[1], x[3]));
            }
            const auto & dbg = snap.target->ekf().debug_info();
            if (dbg.innovation.size() >= 4) {
              ekf_inn_yaw = finite_or(dbg.innovation[0]);
              ekf_inn_pitch = finite_or(dbg.innovation[1]);
              ekf_inn_dist = finite_or(dbg.innovation[2]);
              ekf_inn_angle = finite_or(dbg.innovation[3]);
            }
            ekf_prior_nis = finite_or(dbg.nis);
            ekf_fading_factor = finite_or(dbg.fading_factor, 1.0);
            ekf_q_scale = finite_or(dbg.q_scale, 1.0);
            ekf_angle_r_scale_dist = finite_or(dbg.angle_r_scale_dist, 1.0);
            ekf_angle_r_scale_yaw = finite_or(dbg.angle_r_scale_yaw, 1.0);
            ekf_gate_rejected = dbg.gate_rejected ? 1 : 0;
            ekf_deadlock_released = dbg.deadlock_released ? 1 : 0;
          }
          const double t_sec = finite_or(tools::delta_time(std::chrono::steady_clock::now(), t0));
          const std::string line = fmt::format(
            "{{\"kind\":\"ctrl\",\"t\":{:.6f},\"feedback_mode\":{},\"control\":{},\"fire\":{},"
            "\"command_fire\":{},\"gimbal_yaw\":{:.6f},\"gimbal_yaw_vel\":{:.6f},"
            "\"gimbal_pitch\":{:.6f},\"gimbal_pitch_vel\":{:.6f},\"bullet_speed\":{:.3f},"
            "\"target_yaw\":{:.6f},\"target_pitch\":{:.6f},\"plan_yaw\":{:.6f},"
            "\"plan_yaw_vel\":{:.6f},\"plan_yaw_acc\":{:.6f},\"plan_pitch\":{:.6f},"
            "\"plan_pitch_vel\":{:.6f},\"plan_pitch_acc\":{:.6f},\"fire_dist\":{:.4f},"
            "\"fire_yaw_thresh\":{:.6f},\"fire_pitch_thresh\":{:.6f},\"has_target\":{},"
            "\"target_age_ms\":{:.3f},\"ekf_vx\":{:.4f},\"ekf_vy\":{:.4f},\"ekf_vz\":{:.4f},"
            "\"ekf_w\":{:.4f},\"ekf_speed\":{:.4f},\"ekf_inn_yaw\":{:.6f},"
            "\"ekf_inn_pitch\":{:.6f},\"ekf_inn_dist\":{:.4f},\"ekf_inn_angle\":{:.6f},"
            "\"ekf_prior_nis\":{:.4f},\"ekf_fading_factor\":{:.4f},\"ekf_q_scale\":{:.4f},"
            "\"ekf_angle_r_scale_dist\":{:.4f},\"ekf_angle_r_scale_yaw\":{:.4f},"
            "\"ekf_gate_rejected\":{},\"ekf_deadlock_released\":{}}}",
            t_sec, static_cast<int>(mode), control ? 1 : 0, plan.fire ? 1 : 0, cmd_fire ? 1 : 0,
            finite_or(gs.yaw), finite_or(gs.yaw_vel), finite_or(gs.pitch),
            finite_or(gs.pitch_vel), finite_or(gs.bullet_speed), finite_or(plan.target_yaw),
            finite_or(plan.target_pitch), finite_or(plan.yaw), finite_or(plan.yaw_vel),
            finite_or(plan.yaw_acc), finite_or(plan.pitch), finite_or(plan.pitch_vel),
            finite_or(plan.pitch_acc), finite_or(plan.fire_dist), finite_or(plan.fire_yaw_thresh),
            finite_or(plan.fire_pitch_thresh), has_target ? 1 : 0, target_age_ms, ekf_vx, ekf_vy,
            ekf_vz, ekf_w, ekf_speed, ekf_inn_yaw, ekf_inn_pitch, ekf_inn_dist, ekf_inn_angle,
            ekf_prior_nis, ekf_fading_factor, ekf_q_scale, ekf_angle_r_scale_dist,
            ekf_angle_r_scale_yaw, ekf_gate_rejected, ekf_deadlock_released);
          plotter.send(line);
          write_jsonl(line);
        }
      }
      next_tick += period;
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_tick) {
        next_tick = now + period;
      }
      std::this_thread::sleep_until(next_tick);
    }
  });

  cv::Mat img;
  std::chrono::steady_clock::time_point img_t;
  std::chrono::steady_clock::time_point prev_img_t{};
  auto last_mode = io::GimbalMode::IDLE;
  int result = 0;

  while (!exiter.exit() && !io_failed.load(std::memory_order_acquire) &&
         tools::delta_time(std::chrono::steady_clock::now(), t0) < duration) {
    if (gimbal.is_stopped()) {
      tools::logger()->error("[auto_aim_feedback] Gimbal read_thread stopped.");
      result = 1;
      break;
    }

    main_mod.read_frame(img, img_t);
    const auto t_after_read = std::chrono::steady_clock::now();
    const double frame_dt_ms =
      (prev_img_t.time_since_epoch().count() > 0)
        ? finite_or(tools::delta_time(img_t, prev_img_t) * 1000.0)
        : 0.0;
    prev_img_t = img_t;

    const Eigen::Quaterniond q = gimbal.q(img_t);
    main_mod.set_gimbal_pose(q);

    const auto t_det0 = std::chrono::steady_clock::now();
    auto armors = main_mod.detect(img);
    const auto t_det1 = std::chrono::steady_clock::now();
    auto targets = main_mod.track_standalone(armors, img_t);
    const auto t_trk1 = std::chrono::steady_clock::now();

    const std::string state = main_mod.tracker_state();
    const double detect_ms = finite_or(tools::delta_time(t_det1, t_det0) * 1000.0);
    const double track_ms = finite_or(tools::delta_time(t_trk1, t_det1) * 1000.0);
    const double img_age_ms = finite_or(tools::delta_time(t_trk1, img_t) * 1000.0);
    (void)t_after_read;

    const auto mode = gimbal.mode();
    if (mode != last_mode) {
      tools::logger()->info("[Gimbal] Switch to {}", gimbal.str(mode));
      last_mode = mode;
    }

    if (mode != io::GimbalMode::AUTO_AIM) {
      planner_active.store(false, std::memory_order_release);
      target_queue.push(TargetSnapshot{std::nullopt, img_t});
      gimbal.send(false, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
    } else {
      std::optional<auto_aim::Target> latest_target =
        targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front());
      target_queue.push(TargetSnapshot{std::move(latest_target), img_t});
      planner_active.store(true, std::memory_order_release);
    }

    int obs_valid = 0;
    double obs_yaw = 0.0;
    double obs_pitch = 0.0;
    double obs_dist = 0.0;
    double obs_gimbal_yaw = 0.0;
    double obs_gimbal_pitch = 0.0;
    for (const auto & armor : armors) {
      const Eigen::Vector3d & w = armor.xyz_in_world;
      const Eigen::Vector3d & g = armor.xyz_in_gimbal;
      if (w.allFinite() && g.allFinite() && w.norm() > 0.05 && g.norm() > 0.05) {
        obs_valid = 1;
        obs_dist = finite_or(w.norm());
        obs_yaw = finite_or(std::atan2(w.y(), w.x()));
        obs_pitch = finite_or(-std::atan2(w.z(), std::hypot(w.x(), w.y())));
        obs_gimbal_yaw = finite_or(std::atan2(g.y(), g.x()));
        obs_gimbal_pitch = finite_or(-std::atan2(g.z(), std::hypot(g.x(), g.y())));
        break;
      }
    }

    int has_target = 0;
    double ekf_x = 0.0, ekf_vx = 0.0, ekf_y = 0.0, ekf_vy = 0.0;
    double ekf_z = 0.0, ekf_vz = 0.0, ekf_w = 0.0, ekf_r = 0.0, ekf_l = 0.0, ekf_h = 0.0;
    double ekf_inn_yaw = 0.0, ekf_inn_pitch = 0.0, ekf_inn_dist = 0.0, ekf_inn_angle = 0.0;
    double ekf_prior_nis = 0.0, ekf_nis = 0.0, ekf_fading_factor = 1.0, ekf_q_scale = 1.0;
    double ekf_angle_r_scale_dist = 1.0, ekf_angle_r_scale_yaw = 1.0;
    int ekf_gate_rejected = 0, ekf_deadlock_released = 0, ekf_consecutive_rejects = 0;
    if (!targets.empty()) {
      const auto x = targets.front().ekf_x();
      if (x.size() >= 11) {
        has_target = 1;
        ekf_x = finite_or(x[0]);
        ekf_vx = finite_or(x[1]);
        ekf_y = finite_or(x[2]);
        ekf_vy = finite_or(x[3]);
        ekf_z = finite_or(x[4]);
        ekf_vz = finite_or(x[5]);
        ekf_w = finite_or(x[7]);
        ekf_r = finite_or(x[8]);
        ekf_l = finite_or(x[9]);
        ekf_h = finite_or(x[10]);
      }
      const auto & ekf = targets.front().ekf();
      const auto & dbg = ekf.debug_info();
      if (dbg.innovation.size() >= 4) {
        ekf_inn_yaw = finite_or(dbg.innovation[0]);
        ekf_inn_pitch = finite_or(dbg.innovation[1]);
        ekf_inn_dist = finite_or(dbg.innovation[2]);
        ekf_inn_angle = finite_or(dbg.innovation[3]);
      }
      ekf_prior_nis = finite_or(dbg.nis);
      ekf_nis = finite_or(ekf.last_nis);
      ekf_fading_factor = finite_or(dbg.fading_factor, 1.0);
      ekf_q_scale = finite_or(dbg.q_scale, 1.0);
      ekf_angle_r_scale_dist = finite_or(dbg.angle_r_scale_dist, 1.0);
      ekf_angle_r_scale_yaw = finite_or(dbg.angle_r_scale_yaw, 1.0);
      ekf_gate_rejected = dbg.gate_rejected ? 1 : 0;
      ekf_deadlock_released = dbg.deadlock_released ? 1 : 0;
      ekf_consecutive_rejects = dbg.consecutive_rejects;
    }

    const double t_sec = finite_or(tools::delta_time(std::chrono::steady_clock::now(), t0));
    const std::string line = fmt::format(
      "{{\"kind\":\"vision\",\"t\":{:.6f},\"frame_dt_ms\":{:.3f},\"detect_ms\":{:.3f},"
      "\"track_ms\":{:.3f},\"img_age_ms\":{:.3f},\"armor_count\":{},\"state\":\"{}\","
      "\"obs_valid\":{},\"obs_yaw\":{:.6f},\"obs_pitch\":{:.6f},\"obs_dist\":{:.4f},"
      "\"obs_gimbal_yaw\":{:.6f},\"obs_gimbal_pitch\":{:.6f},\"has_target\":{},"
      "\"ekf_x\":{:.4f},\"ekf_vx\":{:.4f},\"ekf_y\":{:.4f},\"ekf_vy\":{:.4f},"
      "\"ekf_z\":{:.4f},\"ekf_vz\":{:.4f},\"ekf_w\":{:.4f},\"ekf_r\":{:.4f},"
      "\"ekf_l\":{:.4f},\"ekf_h\":{:.4f},\"ekf_inn_yaw\":{:.6f},\"ekf_inn_pitch\":{:.6f},"
      "\"ekf_inn_dist\":{:.4f},\"ekf_inn_angle\":{:.6f},\"ekf_prior_nis\":{:.4f},"
      "\"ekf_nis\":{:.4f},\"ekf_fading_factor\":{:.4f},\"ekf_q_scale\":{:.4f},"
      "\"ekf_angle_r_scale_dist\":{:.4f},\"ekf_angle_r_scale_yaw\":{:.4f},"
      "\"ekf_gate_rejected\":{},\"ekf_deadlock_released\":{},\"ekf_consecutive_rejects\":{}}}",
      t_sec, frame_dt_ms, detect_ms, track_ms, img_age_ms, armors.size(), state, obs_valid,
      obs_yaw, obs_pitch, obs_dist, obs_gimbal_yaw, obs_gimbal_pitch, has_target, ekf_x, ekf_vx,
      ekf_y, ekf_vy, ekf_z, ekf_vz, ekf_w, ekf_r, ekf_l, ekf_h, ekf_inn_yaw, ekf_inn_pitch,
      ekf_inn_dist, ekf_inn_angle, ekf_prior_nis, ekf_nis, ekf_fading_factor, ekf_q_scale,
      ekf_angle_r_scale_dist, ekf_angle_r_scale_yaw, ekf_gate_rejected, ekf_deadlock_released,
      ekf_consecutive_rejects);
    write_jsonl(line);
  }

  planner_active.store(false, std::memory_order_release);
  quit_plan.store(true, std::memory_order_release);
  if (guard.worker.joinable()) guard.worker.join();
  gimbal.send(false, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);

  {
    std::lock_guard<std::mutex> lock(log_mutex);
    record.flush();
    if (!record) result = 1;
  }
  if (io_failed.load(std::memory_order_acquire)) result = 1;
  return result;
}
