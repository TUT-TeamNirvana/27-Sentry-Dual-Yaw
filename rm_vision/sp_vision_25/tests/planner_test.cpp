#include "tasks/auto_aim/planner/planner.hpp"

#include <arpa/inet.h>
#include <fmt/core.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "io/gimbal/gimbal.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |           | 输出命令行参数说明    }"
  "{d              | 3.0       | Target距离(m)       }"
  "{w              | 5.0       | Target角速度(rad/s) }"
  "{host           | 127.0.0.1 | PlotJuggler UDP目标IP }"
  "{port           | 9870      | PlotJuggler UDP端口   }"
  "{duration       | 30        | 测试时长(s)，最多600s }"
  "{output         |           | 原始JSONL记录路径 }"
  "{@config-path   |           | yaml配置文件路径     }";

namespace
{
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
}  // namespace

int main(int argc, char * argv[])
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  auto d = cli.get<double>("d");
  auto w = cli.get<double>("w");
  auto host = cli.get<std::string>("host");
  auto port = cli.get<int>("port");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  const double duration = cli.get<double>("duration");
  const auto output = cli.get<std::string>("output");
  if (!cli.check() || !std::isfinite(duration) || duration <= 0 || duration > 600 ||
      !std::isfinite(d) || d <= 0 || !std::isfinite(w) || output.empty()) {
    throw std::invalid_argument("Require d>0, finite w, duration in (0,600], and --output path");
  }
  std::ofstream record(output);
  if (!record) throw std::runtime_error("Cannot open output: " + output);

  tools::Exiter exiter;
  UdpJsonSender plotter(host, port);

  io::Gimbal gimbal(config_path);
  auto_aim::Planner planner(config_path);
  auto_aim::Target target(d, w, 0.2, 0.1);

  tools::logger()->info(
    "[planner_test] NO FIRE; control requires AUTO_AIM. Streaming UDP JSON to {}:{} (d={:.2f}m, w={:.2f}rad/s, Ctrl+C to stop)",
    host, port, d, w);

  auto t0 = std::chrono::steady_clock::now();

  int result = 0;
  while (!exiter.exit() && tools::delta_time(std::chrono::steady_clock::now(), t0) < duration) {
    if (gimbal.is_stopped()) {
      tools::logger()->error("[planner_test] Serial feedback reader stopped");
      result = 1;
      break;
    }
    target.predict(0.01);

    auto gs = gimbal.state();
    auto plan = planner.plan(target, gs.bullet_speed);

    const auto mode = gimbal.mode();
    const bool control = mode == io::GimbalMode::AUTO_AIM && plan.control;
    if (control) {
      gimbal.send(true, false, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
                  plan.pitch_acc);
    } else {
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    }

    const double t = tools::delta_time(std::chrono::steady_clock::now(), t0);
    const std::string payload = fmt::format(
      "{{\"t\":{:.6f},\"gimbal_yaw\":{:.6f},\"gimbal_yaw_vel\":{:.6f},"
      "\"gimbal_pitch\":{:.6f},\"gimbal_pitch_vel\":{:.6f},"
      "\"target_yaw\":{:.6f},\"target_pitch\":{:.6f},"
      "\"plan_yaw\":{:.6f},\"plan_yaw_vel\":{:.6f},\"plan_yaw_acc\":{:.6f},"
      "\"plan_pitch\":{:.6f},\"plan_pitch_vel\":{:.6f},\"plan_pitch_acc\":{:.6f},"
      "\"fire\":{},\"command_fire\":0,\"control\":{},\"feedback_mode\":{},"
      "\"fire_dist\":{:.4f},\"fire_yaw_thresh\":{:.6f},\"fire_pitch_thresh\":{:.6f}}}",
      t, gs.yaw, gs.yaw_vel, gs.pitch, gs.pitch_vel, plan.target_yaw, plan.target_pitch, plan.yaw,
      plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel, plan.pitch_acc, plan.fire ? 1 : 0, control ? 1 : 0,
      static_cast<int>(mode), plan.fire_dist, plan.fire_yaw_thresh, plan.fire_pitch_thresh);
    plotter.send(payload);
    record << payload << '\n';
    if (!record) {
      tools::logger()->error("[planner_test] Recording failed: {}", output);
      result = 1;
      break;
    }

    std::this_thread::sleep_for(10ms);
  }

  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  record.flush();
  if (!record) result = 1;
  return result;
}