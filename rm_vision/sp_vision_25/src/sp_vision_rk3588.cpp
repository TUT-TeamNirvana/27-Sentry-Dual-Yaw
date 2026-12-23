#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iostream>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <opencv2/core/utility.hpp>
#include <yaml-cpp/yaml.h>

#ifdef __linux__
#include <pthread.h>
#include <sched.h>
#endif

#include "io/cboard.hpp"
#include "io/command.hpp"
#include "io/gimbal/gimbal.hpp"
#include "rk3588_main_auto_aim.hpp"
#include "rk3588_omniperception.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/thread_safe_queue.hpp"

namespace
{
using namespace std::chrono_literals;
namespace fs = std::filesystem;

struct RuntimeConfig
{
  std::string config_path;
  std::string comm_type;
  bool enable_main_auto_aim = false;
  bool enable_omniperception = false;
  std::vector<int> main_thread_cpus;
  std::vector<int> omni_cpu_cores;
  int opencv_num_threads = -1;
  double control_rate_hz = 100.0;
};

void require_node(const YAML::Node & node, const std::string & name)
{
  if (!node || !node.IsDefined() || node.IsNull()) {
    throw std::invalid_argument("Missing required config key: " + name);
  }
}

template <typename T>
T require_scalar(const YAML::Node & root, const std::string & name)
{
  require_node(root[name], name);
  try {
    return root[name].as<T>();
  } catch (const std::exception & e) {
    throw std::invalid_argument("Invalid config value for '" + name + "': " + e.what());
  }
}

std::string require_nonempty_string(const YAML::Node & root, const std::string & name)
{
  const auto v = require_scalar<std::string>(root, name);
  if (v.empty()) {
    throw std::invalid_argument("Config key '" + name + "' must not be empty");
  }
  return v;
}

RuntimeConfig validate_config(const std::string & config_path)
{
  if (!fs::is_regular_file(config_path)) {
    throw std::runtime_error("Config file does not exist: " + config_path);
  }

  const YAML::Node yaml = YAML::LoadFile(config_path);
  if (!yaml || !yaml.IsMap()) {
    throw std::invalid_argument("Config root must be a YAML mapping: " + config_path);
  }

  RuntimeConfig cfg;
  cfg.config_path = config_path;

  const auto enemy_color = require_nonempty_string(yaml, "enemy_color");
  if (enemy_color != "red" && enemy_color != "blue") {
    throw std::invalid_argument("Config 'enemy_color' must be 'red' or 'blue', got: " + enemy_color);
  }

  cfg.comm_type = require_nonempty_string(yaml, "comm_type");
  if (cfg.comm_type != "gimbal" && cfg.comm_type != "cboard") {
    throw std::invalid_argument(
      "Config 'comm_type' must be 'gimbal' or 'cboard', got: " + cfg.comm_type);
  }

  cfg.enable_main_auto_aim = require_scalar<bool>(yaml, "enable_main_auto_aim");
  cfg.enable_omniperception = require_scalar<bool>(yaml, "enable_omniperception");
  if (!cfg.enable_main_auto_aim && !cfg.enable_omniperception) {
    throw std::invalid_argument(
      "At least one of 'enable_main_auto_aim' or 'enable_omniperception' must be true");
  }

  if (const auto node = yaml["main_thread_cpu"]) {
    if (node.IsScalar()) {
      const int core = node.as<int>();
      if (core < -1) {
        throw std::invalid_argument("Config 'main_thread_cpu' must be >= -1");
      }
      if (core >= 0) {
        cfg.main_thread_cpus = {core};
      }
    } else if (node.IsSequence()) {
      auto cores = node.as<std::vector<int>>();
      if (cores.empty()) {
        throw std::invalid_argument("Config 'main_thread_cpu' list must not be empty");
      }
      for (int c : cores) {
        if (c < 0) {
          throw std::invalid_argument("Config 'main_thread_cpu' entries must be >= 0");
        }
      }
      cfg.main_thread_cpus = std::move(cores);
    } else {
      throw std::invalid_argument("Config 'main_thread_cpu' must be an integer or list of integers");
    }
  }

  if (cfg.comm_type == "gimbal") {
    (void)require_nonempty_string(yaml, "com_port");
    const int com_baudrate = require_scalar<int>(yaml, "com_baudrate");
    if (com_baudrate <= 0) {
      throw std::invalid_argument(
        "Config 'com_baudrate' must be > 0, got: " + std::to_string(com_baudrate));
    }
    if (const auto node = yaml["serial_reconnect_timeout_s"];
        node && node.IsDefined() && !node.IsNull()) {
      int timeout_s = 0;
      try {
        timeout_s = node.as<int>();
      } catch (const std::exception & e) {
        throw std::invalid_argument(
          std::string("Invalid config value for 'serial_reconnect_timeout_s': ") + e.what());
      }
      if (timeout_s < 0) {
        throw std::invalid_argument(
          "Config 'serial_reconnect_timeout_s' must be >= 0, got: " + std::to_string(timeout_s));
      }
    }
    if (const auto rate_node = yaml["control_rate_hz"];
        rate_node && rate_node.IsDefined() && !rate_node.IsNull()) {
      double rate_hz = 0.0;
      try {
        rate_hz = rate_node.as<double>();
      } catch (const std::exception & e) {
        throw std::invalid_argument(
          std::string("Invalid config value for 'control_rate_hz': ") + e.what());
      }
      if (!std::isfinite(rate_hz) || rate_hz < 10.0 || rate_hz > 500.0) {
        throw std::invalid_argument(
          "Config 'control_rate_hz' must be in [10, 500], got: " + std::to_string(rate_hz));
      }
      cfg.control_rate_hz = rate_hz;
    }
  } else {
    (void)require_nonempty_string(yaml, "can_interface");
    require_node(yaml["quaternion_canid"], "quaternion_canid");
    require_node(yaml["bullet_speed_canid"], "bullet_speed_canid");
    require_node(yaml["send_canid"], "send_canid");
  }

  if (cfg.enable_main_auto_aim) {
    sp_rk3588::MainAutoAimModule::validate_config(yaml, config_path, cfg.comm_type);
  }
  if (cfg.enable_omniperception) {
    (void)sp_rk3588::OmniAutoAimModule::validate_config(yaml, config_path);
    if (const auto omni = yaml["omniperception"]) {
      if (omni["cpu_cores"]) {
        cfg.omni_cpu_cores = omni["cpu_cores"].as<std::vector<int>>();
      }
      if (omni["opencv_num_threads"]) {
        cfg.opencv_num_threads = omni["opencv_num_threads"].as<int>();
      }
    }
  }

  return cfg;
}

void pin_current_thread(const std::vector<int> & cpu_cores, const char * label)
{
  if (cpu_cores.empty()) return;
#ifdef __linux__
  cpu_set_t set;
  CPU_ZERO(&set);
  std::string cpu_list;
  for (size_t i = 0; i < cpu_cores.size(); ++i) {
    CPU_SET(cpu_cores[i], &set);
    if (i > 0) cpu_list += ",";
    cpu_list += std::to_string(cpu_cores[i]);
  }
  const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  if (rc != 0) {
    throw std::runtime_error(
      std::string("Failed to pin ") + label + " thread to CPU [" + cpu_list +
      "], err=" + std::to_string(rc));
  }
  tools::logger()->info("[sp_vision_rk3588] Pinned {} thread to CPU [{}].", label, cpu_list);
#else
  (void)label;
#endif
}

#ifdef __linux__
void get_current_affinity(cpu_set_t & set)
{
  CPU_ZERO(&set);
  const int rc = pthread_getaffinity_np(pthread_self(), sizeof(set), &set);
  if (rc != 0) {
    throw std::runtime_error("Failed to read thread CPU affinity, err=" + std::to_string(rc));
  }
}

void set_current_affinity(const cpu_set_t & set)
{
  const int rc = pthread_setaffinity_np(pthread_self(), sizeof(set), &set);
  if (rc != 0) {
    throw std::runtime_error("Failed to restore thread CPU affinity, err=" + std::to_string(rc));
  }
}
#endif

struct PlanThreadGuard
{
  std::atomic<bool> & quit_flag;
  std::thread worker;
  ~PlanThreadGuard()
  {
    quit_flag.store(true, std::memory_order_release);
    if (worker.joinable()) {
      worker.join();
    }
  }
};

struct MpcSendGate
{
  std::mutex send_mutex;
  std::atomic<uint64_t> control_epoch{0};
  std::atomic<bool> planner_active{false};
};

void start_mpc_plan_thread(
  PlanThreadGuard & guard, std::atomic<bool> & quit_plan, MpcSendGate & gate,
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> & target_queue,
  sp_rk3588::MainAutoAimModule & main_mod, io::Gimbal & gimbal, double control_rate_hz,
  const std::vector<int> & main_thread_cpus)
{
  const auto period = std::chrono::microseconds(
    std::max<int64_t>(1000, std::llround(1e6 / control_rate_hz)));
  tools::logger()->info(
    "[sp_vision_rk3588] MPC control loop started (target={:.1f} Hz, period={} us).",
    control_rate_hz, period.count());
  guard.worker = std::thread([&, period, main_thread_cpus]() {
    pin_current_thread(main_thread_cpus, "mpc-control");
    auto next_tick = std::chrono::steady_clock::now();
    while (!quit_plan.load(std::memory_order_acquire)) {
      if (gate.planner_active.load(std::memory_order_acquire) && !target_queue.empty()) {
        const uint64_t epoch = gate.control_epoch.load(std::memory_order_acquire);
        auto target = target_queue.front();
        const auto gs = gimbal.state();
        const auto plan = main_mod.plan(target, gs.bullet_speed);
        std::lock_guard<std::mutex> lock(gate.send_mutex);
        if (!quit_plan.load(std::memory_order_acquire) &&
            gate.planner_active.load(std::memory_order_acquire) &&
            gate.control_epoch.load(std::memory_order_acquire) == epoch) {
          gimbal.send(
            plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch,
            plan.pitch_vel, plan.pitch_acc);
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
}

void send_direct_gimbal(
  MpcSendGate & gate, tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> & target_queue,
  io::Gimbal & gimbal, bool control, bool fire, float yaw, float pitch)
{
  gate.control_epoch.fetch_add(1, std::memory_order_acq_rel);
  std::lock_guard<std::mutex> lock(gate.send_mutex);
  gate.planner_active.store(false, std::memory_order_release);
  target_queue.push(std::nullopt);
  gimbal.send(control, fire, yaw, 0.0f, 0.0f, pitch, 0.0f, 0.0f);
}

void send_direct_omni_search(
  MpcSendGate & gate, tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> & target_queue,
  io::Gimbal & gimbal, bool active, float big_yaw_yaw, float big_yaw_pitch)
{
  gate.control_epoch.fetch_add(1, std::memory_order_acq_rel);
  std::lock_guard<std::mutex> lock(gate.send_mutex);
  gate.planner_active.store(false, std::memory_order_release);
  target_queue.push(std::nullopt);
  gimbal.send_omni_search(active, big_yaw_yaw, big_yaw_pitch);
}

void run_main_only(
  const tools::Exiter & exiter, const std::string & comm_type,
  const std::vector<int> & main_thread_cpus, double control_rate_hz,
  sp_rk3588::MainAutoAimModule & main_mod, io::Gimbal * gimbal, io::CBoard * cboard)
{
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);
  std::atomic<bool> quit_plan{false};
  MpcSendGate gate;
  PlanThreadGuard plan_guard{quit_plan, {}};

  if (comm_type == "gimbal") {
    start_mpc_plan_thread(
      plan_guard, quit_plan, gate, target_queue, main_mod, *gimbal, control_rate_hz,
      main_thread_cpus);
  }

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  auto last_gimbal_mode = io::GimbalMode::IDLE;

  while (!exiter.exit()) {
    if (comm_type == "gimbal" && gimbal->is_stopped()) {
      tools::logger()->error(
        "[sp_vision_rk3588] Gimbal read_thread stopped permanently; exiting main loop.");
      break;
    }
    main_mod.read_frame(img, t);
    const Eigen::Quaterniond q =
      (comm_type == "gimbal") ? gimbal->q(t) : cboard->imu_at(t - 1ms);
    const Eigen::Vector3d gimbal_pos = main_mod.set_gimbal_pose(q);
    auto armors = main_mod.detect(img);

    if (comm_type == "gimbal") {
      if (gimbal->is_stopped()) {
        tools::logger()->error(
          "[sp_vision_rk3588] Gimbal read_thread stopped permanently; exiting main loop.");
        break;
      }
      const auto mode = gimbal->mode();
      if (mode != last_gimbal_mode) {
        tools::logger()->info("[Gimbal] Switch to {}", gimbal->str(mode));
        last_gimbal_mode = mode;
      }
      if (mode != io::GimbalMode::AUTO_AIM) {
        send_direct_gimbal(gate, target_queue, *gimbal, false, false, 0.0f, 0.0f);
        continue;
      }
      auto targets = main_mod.track_standalone(armors, t);
      target_queue.push(
        targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front()));
      gate.planner_active.store(true, std::memory_order_release);
    } else {
      auto targets = main_mod.track_standalone(armors, t);
      auto command = main_mod.aim(targets, t, cboard->bullet_speed);
      command.shoot = main_mod.shoot(command, targets, gimbal_pos);
      cboard->send(command);
    }
  }

  gate.control_epoch.fetch_add(1, std::memory_order_acq_rel);
  gate.planner_active.store(false, std::memory_order_release);
}

void run_omni_only(
  const tools::Exiter & exiter, const std::string & comm_type,
  sp_rk3588::OmniAutoAimModule & omni_mod, io::Gimbal * gimbal, io::CBoard * cboard)
{
  const auto period = std::chrono::milliseconds(omni_mod.poll_interval_ms());
  auto last_gimbal_mode = io::GimbalMode::IDLE;

  while (!exiter.exit()) {
    if (comm_type == "gimbal" && gimbal->is_stopped()) {
      tools::logger()->error(
        "[sp_vision_rk3588] Gimbal read_thread stopped permanently; exiting main loop.");
      break;
    }
    const auto dq = omni_mod.poll_sorted();

    if (comm_type == "gimbal") {
      const auto mode = gimbal->mode();
      if (mode != last_gimbal_mode) {
        tools::logger()->info("[Gimbal] Switch to {}", gimbal->str(mode));
        last_gimbal_mode = mode;
      }
      if (mode != io::GimbalMode::AUTO_AIM) {
        omni_mod.clear_search_hold();
        gimbal->send(false, false, 0, 0, 0, 0, 0, 0);
      } else {
        const auto cmd = omni_mod.decide_search_relative(dq);
        gimbal->send_omni_search(
          cmd.control, static_cast<float>(cmd.yaw), static_cast<float>(cmd.pitch));
      }
    } else {
      const auto now = std::chrono::steady_clock::now();
      const Eigen::Quaterniond q = cboard->imu_at(now - 1ms);
      const double current_yaw = tools::eulers(q.toRotationMatrix(), 2, 1, 0)[0];
      const auto cmd = omni_mod.decide_search(dq, current_yaw, now);
      cboard->send(cmd);
    }

    std::this_thread::sleep_for(period);
  }
}

void run_main_and_omni(
  const tools::Exiter & exiter, const std::string & comm_type,
  const std::vector<int> & main_thread_cpus, double control_rate_hz,
  sp_rk3588::MainAutoAimModule & main_mod, sp_rk3588::OmniAutoAimModule & omni_mod,
  io::Gimbal * gimbal, io::CBoard * cboard)
{
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);
  std::atomic<bool> quit_plan{false};
  MpcSendGate gate;
  PlanThreadGuard plan_guard{quit_plan, {}};

  if (comm_type == "gimbal") {
    start_mpc_plan_thread(
      plan_guard, quit_plan, gate, target_queue, main_mod, *gimbal, control_rate_hz,
      main_thread_cpus);
  }

  cv::Mat img;
  std::chrono::steady_clock::time_point t;
  auto last_gimbal_mode = io::GimbalMode::IDLE;

  while (!exiter.exit()) {
    if (comm_type == "gimbal" && gimbal->is_stopped()) {
      tools::logger()->error(
        "[sp_vision_rk3588] Gimbal read_thread stopped permanently; exiting main loop.");
      break;
    }
    main_mod.read_frame(img, t);
    const Eigen::Quaterniond q =
      (comm_type == "gimbal") ? gimbal->q(t) : cboard->imu_at(t - 1ms);
    const Eigen::Vector3d gimbal_pos = main_mod.set_gimbal_pose(q);
    auto armors = main_mod.detect(img);

    omni_mod.filter_and_prioritize(armors);
    const auto dq = omni_mod.poll_sorted();
    auto [switch_target, targets] = main_mod.track_with_omni(dq, armors, t);
    const auto state = main_mod.tracker_state();

    if (comm_type == "gimbal") {
      if (gimbal->is_stopped()) {
        tools::logger()->error(
          "[sp_vision_rk3588] Gimbal read_thread stopped permanently; exiting main loop.");
        break;
      }
      const auto mode = gimbal->mode();
      if (mode != last_gimbal_mode) {
        tools::logger()->info("[Gimbal] Switch to {}", gimbal->str(mode));
        last_gimbal_mode = mode;
      }
      if (mode != io::GimbalMode::AUTO_AIM) {
        omni_mod.clear_search_hold();
        send_direct_gimbal(gate, target_queue, *gimbal, false, false, 0.0f, 0.0f);
        continue;
      }
      if (state == "switching") {
        const auto cmd = omni_mod.update_switching_relative(switch_target, t);
        send_direct_omni_search(
          gate, target_queue, *gimbal, cmd.control, static_cast<float>(cmd.yaw),
          static_cast<float>(cmd.pitch));
      } else if (state == "lost") {
        const auto cmd = omni_mod.decide_search_relative(dq, t);
        send_direct_omni_search(
          gate, target_queue, *gimbal, cmd.control, static_cast<float>(cmd.yaw),
          static_cast<float>(cmd.pitch));
      } else {
        omni_mod.clear_search_hold();
        target_queue.push(
          targets.empty() ? std::nullopt : std::optional<auto_aim::Target>(targets.front()));
        gate.planner_active.store(true, std::memory_order_release);
      }
    } else {
      io::Command command{false, false, 0, 0};
      if (state == "switching") {
        command = omni_mod.update_switching(switch_target, gimbal_pos[0], t);
      } else if (state == "lost") {
        command = omni_mod.decide_search(dq, gimbal_pos[0], t);
      } else {
        omni_mod.clear_search_hold();
        command = main_mod.aim(targets, t, cboard->bullet_speed);
        command.shoot = main_mod.shoot(command, targets, gimbal_pos);
      }
      cboard->send(command);
    }
  }

  gate.control_epoch.fetch_add(1, std::memory_order_acq_rel);
  gate.planner_active.store(false, std::memory_order_release);
}

void print_usage(const char * argv0)
{
  std::cout << "Usage: " << argv0 << " <config.yaml> [--check-config]\n"
            << "  <config.yaml>   Path to robot YAML configuration (required)\n"
            << "  --check-config  Validate config and initialize enabled modules without opening hardware\n";
}
}  // namespace

int main(int argc, char * argv[])
{
  std::string config_path;
  bool check_config_only = false;

  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help") {
      print_usage(argv[0]);
      return 0;
    }
    if (arg == "--check-config") {
      check_config_only = true;
      continue;
    }
    if (!arg.empty() && arg[0] == '-') {
      std::cerr << "Unknown option: " << arg << "\n";
      print_usage(argv[0]);
      return 2;
    }
    if (!config_path.empty()) {
      std::cerr << "Unexpected extra positional argument: " << arg << "\n";
      print_usage(argv[0]);
      return 2;
    }
    config_path = arg;
  }

  if (config_path.empty()) {
    std::cerr << "Missing required <config.yaml> argument.\n";
    print_usage(argv[0]);
    return 2;
  }

  try {
    // 1. Fail-Fast config validation per enabled subsystem.
    const RuntimeConfig cfg = validate_config(config_path);

    // 2. Logging and signal exit handler (SIGINT & SIGTERM).
    tools::Exiter exiter;
    tools::logger()->info(
      "[sp_vision_rk3588] Config validated: {} (comm_type={}, main_auto_aim={}, omniperception={})",
      cfg.config_path, cfg.comm_type, cfg.enable_main_auto_aim, cfg.enable_omniperception);

    const bool init_hardware = !check_config_only;

#ifdef __linux__
    cpu_set_t orig_affinity;
    get_current_affinity(orig_affinity);
    if (init_hardware && cfg.enable_main_auto_aim && !cfg.main_thread_cpus.empty()) {
      // Pin main thread before instantiating comms, Daheng SDK, and OpenCV TBB pool
      // so their internal acquisition/worker threads inherit main_thread_cpu big cores.
      pin_current_thread(cfg.main_thread_cpus, "main/daheng/comms");
    }
#endif

    // 3. Instantiate communication before vision hardware/threads when running live,
    //    so comms outlives worker threads during RAII unwind.
    std::unique_ptr<io::Gimbal> gimbal;
    std::unique_ptr<io::CBoard> cboard;
    if (init_hardware) {
      if (cfg.comm_type == "gimbal") {
        gimbal = std::make_unique<io::Gimbal>(cfg.config_path);
      } else {
        cboard = std::make_unique<io::CBoard>(cfg.config_path);
      }
    }

    // 4. Construct only the enabled auto-aim modules.
    std::unique_ptr<sp_rk3588::MainAutoAimModule> main_mod;
    std::unique_ptr<sp_rk3588::OmniAutoAimModule> omni_mod;
    if (cfg.enable_main_auto_aim) {
      main_mod = std::make_unique<sp_rk3588::MainAutoAimModule>(
        cfg.config_path, cfg.comm_type, init_hardware);
      if (init_hardware && !cfg.main_thread_cpus.empty()) {
        if (cfg.opencv_num_threads > 0) {
          cv::setNumThreads(cfg.opencv_num_threads);
        }
        // Spawn OpenCV TBB worker pool while pinned to main_thread_cpu big cores.
        cv::parallel_for_(cv::Range(0, 64), [](const cv::Range &) {});
      }
    }
    if (cfg.enable_omniperception) {
#ifdef __linux__
      if (init_hardware) {
        if (!cfg.omni_cpu_cores.empty()) {
          pin_current_thread(cfg.omni_cpu_cores, "omni-init");
        } else {
          set_current_affinity(orig_affinity);
        }
      }
#endif
      omni_mod = std::make_unique<sp_rk3588::OmniAutoAimModule>(cfg.config_path, init_hardware);
#ifdef __linux__
      if (init_hardware) {
        if (cfg.enable_main_auto_aim && !cfg.main_thread_cpus.empty()) {
          pin_current_thread(cfg.main_thread_cpus, "main-loop");
        } else {
          set_current_affinity(orig_affinity);
        }
      }
#endif
    }

    if (check_config_only) {
      std::string summary;
      if (main_mod) {
        summary += main_mod->has_planner()
                     ? "MainAutoAim(Detector, Solver, Tracker, Planner)"
                     : "MainAutoAim(Detector, Solver, Tracker, Aimer, Shooter)";
      }
      if (omni_mod) {
        if (!summary.empty()) summary += " + ";
        summary += "OmniAutoAim(Decider)";
      }
      tools::logger()->info("[sp_vision_rk3588] --check-config passed: {}", summary);
      return 0;
    }

    tools::logger()->info("[sp_vision_rk3588] Main loop started.");
    if (main_mod && omni_mod) {
      run_main_and_omni(
        exiter, cfg.comm_type, cfg.main_thread_cpus, cfg.control_rate_hz, *main_mod, *omni_mod,
        gimbal.get(), cboard.get());
    } else if (main_mod) {
      run_main_only(
        exiter, cfg.comm_type, cfg.main_thread_cpus, cfg.control_rate_hz, *main_mod, gimbal.get(),
        cboard.get());
    } else {
      run_omni_only(exiter, cfg.comm_type, *omni_mod, gimbal.get(), cboard.get());
    }

    if (gimbal) {
      gimbal->send(false, false, 0, 0, 0, 0, 0, 0);
      if (gimbal->is_stopped()) {
        tools::logger()->error(
          "[sp_vision_rk3588] Exiting with code 1 because gimbal serial read_thread stopped.");
        return 1;
      }
    }
    if (cboard) {
      cboard->send(io::Command{false, false, 0, 0});
    }
    tools::logger()->info("[sp_vision_rk3588] Shutdown complete.");
  } catch (const std::exception & e) {
    std::cerr << "[sp_vision_rk3588] Fatal: " << e.what() << "\n";
    return 1;
  }

  return 0;
}
