#include <arpa/inet.h>
#include <fmt/core.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <iostream>
#include <opencv2/opencv.hpp>
#include <stdexcept>
#include <string>
#include <thread>

#include "tasks/auto_aim/planner/planner.hpp"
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

  tools::Exiter exiter;
  UdpJsonSender plotter(host, port);

  auto_aim::Planner planner(config_path);
  auto_aim::Target target(d, w, 0.2, 0.1);

  tools::logger()->info(
    "[planner_test_offline] Streaming UDP JSON to {}:{} (d={:.2f}m, w={:.2f}rad/s, Ctrl+C to stop)",
    host, port, d, w);

  auto t0 = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    target.predict(0.01);

    auto plan = planner.plan(target, 22);
    const double t = tools::delta_time(std::chrono::steady_clock::now(), t0);

    const std::string payload = fmt::format(
      "{{\"t\":{:.6f},\"target_yaw\":{:.6f},\"target_pitch\":{:.6f},"
      "\"plan_yaw\":{:.6f},\"plan_yaw_vel\":{:.6f},\"plan_yaw_acc\":{:.6f},"
      "\"plan_pitch\":{:.6f},\"plan_pitch_vel\":{:.6f},\"plan_pitch_acc\":{:.6f},"
      "\"fire\":{},\"fire_dist\":{:.4f},\"fire_yaw_thresh\":{:.6f},\"fire_pitch_thresh\":{:.6f}}}",
      t, plan.target_yaw, plan.target_pitch, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch,
      plan.pitch_vel, plan.pitch_acc, plan.fire ? 1 : 0, plan.fire_dist, plan.fire_yaw_thresh,
      plan.fire_pitch_thresh);
    plotter.send(payload);

    std::this_thread::sleep_for(10ms);
  }

  return 0;
}