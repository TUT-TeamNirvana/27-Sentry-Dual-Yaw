#pragma once
#include <cmath>
#include <string>
#include <limits>
namespace rm_vision {
class StampOrder {
 public:
  bool observe(double now) {
    const bool rollback = now < now_;
    if (rollback) stamp_ = -std::numeric_limits<double>::infinity();
    now_ = now;
    return rollback;
  }
  bool accept(double stamp, double now, double timeout = .25) {
    observe(now);
    if (!std::isfinite(stamp) || !std::isfinite(now) || now < stamp ||
        now - stamp > timeout || stamp <= stamp_) return false;
    stamp_ = stamp;
    return true;
  }
 private:
  double now_{-std::numeric_limits<double>::infinity()};
  double stamp_{-std::numeric_limits<double>::infinity()};
};
inline bool handoff_matches(const std::string & actual, const std::string & wanted,
                            double yaw, double expected, double tolerance, bool tracking) {
  return actual == wanted && !wanted.empty() && std::isfinite(yaw) &&
    std::isfinite(expected) && std::isfinite(tolerance) && tolerance > 0 &&
    (tracking || std::abs(std::remainder(yaw - expected, 2 * std::acos(-1.))) <= tolerance);
}
}
