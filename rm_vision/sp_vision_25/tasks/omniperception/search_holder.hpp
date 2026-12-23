#ifndef OMNIPERCEPTION__SEARCH_HOLDER_HPP
#define OMNIPERCEPTION__SEARCH_HOLDER_HPP

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "io/command.hpp"
#include "tasks/auto_aim/armor.hpp"
#include "tasks/omniperception/detection.hpp"

namespace omniperception
{
constexpr double kSearchPi = 3.14159265358979323846;

inline double wrap_rad(double angle)
{
  return std::remainder(angle, 2.0 * kSearchPi);
}

struct SearchHoldConfig
{
  double hold_time_s = 0.5;
  double switch_hold_time_s = 1.5;
  double max_age_s = 0.3;
  double refresh_angle_rad = 35.0 * kSearchPi / 180.0;
};

// Latches absolute world-frame search/switching guidance across fast main-loop ticks
// so 10 Hz auxiliary detections hold smoothly without pulsing mode=0, without
// accumulating delta_yaw while the gimbal turns, and without ping-ponging between
// equal-priority targets on opposite cameras.
class SearchTargetHolder
{
public:
  explicit SearchTargetHolder(SearchHoldConfig cfg = {}) : cfg_(cfg)
  {
    if (!std::isfinite(cfg_.hold_time_s) || cfg_.hold_time_s <= 0.0) {
      throw std::invalid_argument("omniperception: search_hold_time must be > 0");
    }
    if (!std::isfinite(cfg_.switch_hold_time_s) || cfg_.switch_hold_time_s <= 0.0) {
      throw std::invalid_argument("omniperception: switch_hold_time must be > 0");
    }
    if (!std::isfinite(cfg_.max_age_s) || cfg_.max_age_s <= 0.0) {
      throw std::invalid_argument("omniperception: search_max_age must be > 0");
    }
    if (!std::isfinite(cfg_.refresh_angle_rad) || cfg_.refresh_angle_rad < 0.0 ||
        cfg_.refresh_angle_rad > kSearchPi) {
      throw std::invalid_argument("omniperception: search_refresh_angle_deg must be in [0, 180]");
    }
  }

  void clear() noexcept { active_ = false; }

  bool active() const noexcept { return active_; }

  io::Command current(std::chrono::steady_clock::time_point now)
  {
    if (!active_ || now > expire_at_) {
      active_ = false;
      return io::Command{false, false, 0.0, 0.0};
    }
    return io::Command{true, false, held_yaw_, held_pitch_};
  }

  io::Command latch_switch(
    const DetectionResult & dr, double current_gimbal_yaw,
    std::chrono::steady_clock::time_point now)
  {
    if (!dr.armors.empty() && std::isfinite(dr.delta_yaw) && std::isfinite(dr.delta_pitch) &&
        std::isfinite(current_gimbal_yaw)) {
      held_yaw_ = wrap_rad(dr.delta_yaw + current_gimbal_yaw);
      held_pitch_ = wrap_rad(dr.delta_pitch);
      held_priority_ = dr.armors.front().priority;
      expire_at_ = now + to_duration(cfg_.switch_hold_time_s);
      active_ = true;
    }
    return current(now);
  }

  io::Command update_lost(
    const std::vector<DetectionResult> & dq, double current_gimbal_yaw,
    std::chrono::steady_clock::time_point now)
  {
    if (active_ && now > expire_at_) {
      active_ = false;
    }
    if (!std::isfinite(current_gimbal_yaw)) {
      active_ = false;
      return io::Command{false, false, 0.0, 0.0};
    }

    for (const auto & dr : dq) {
      if (dr.armors.empty()) continue;
      if (!std::isfinite(dr.delta_yaw) || !std::isfinite(dr.delta_pitch)) continue;

      if (dr.timestamp != std::chrono::steady_clock::time_point{}) {
        const double age = std::chrono::duration<double>(now - dr.timestamp).count();
        if (!std::isfinite(age) || age > cfg_.max_age_s || age < -0.05) continue;
      }

      const auto cand_prio = dr.armors.front().priority;
      if (active_ && cand_prio > held_priority_) {
        break;  // dq is sorted by ascending priority value (smaller = higher priority)
      }

      const double cand_yaw = wrap_rad(dr.delta_yaw + current_gimbal_yaw);
      const double cand_pitch = wrap_rad(dr.delta_pitch);
      const bool near_current =
        active_ && std::abs(wrap_rad(cand_yaw - held_yaw_)) <= cfg_.refresh_angle_rad;

      if (!active_ || cand_prio < held_priority_ || (cand_prio == held_priority_ && near_current)) {
        held_yaw_ = cand_yaw;
        held_pitch_ = cand_pitch;
        held_priority_ = cand_prio;
        expire_at_ = now + to_duration(cfg_.hold_time_s);
        active_ = true;
        break;
      }
    }

    return current(now);
  }

  io::Command latch_switch_relative(
    const DetectionResult & dr, std::chrono::steady_clock::time_point now)
  {
    return latch_switch(dr, 0.0, now);
  }

  io::Command update_lost_relative(
    const std::vector<DetectionResult> & dq, std::chrono::steady_clock::time_point now)
  {
    return update_lost(dq, 0.0, now);
  }

private:
  static std::chrono::steady_clock::duration to_duration(double seconds)
  {
    return std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(seconds));
  }

  SearchHoldConfig cfg_;
  bool active_ = false;
  double held_yaw_ = 0.0;
  double held_pitch_ = 0.0;
  auto_aim::ArmorPriority held_priority_ = auto_aim::ArmorPriority::fifth;
  std::chrono::steady_clock::time_point expire_at_{};
};

}  // namespace omniperception

#endif  // OMNIPERCEPTION__SEARCH_HOLDER_HPP
