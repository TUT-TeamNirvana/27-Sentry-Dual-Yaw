#ifndef TOOLS__EXTENDED_KALMAN_FILTER_HPP
#define TOOLS__EXTENDED_KALMAN_FILTER_HPP

#include <Eigen/Dense>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

namespace tools
{
struct EkfAdaptiveConfig
{
  bool enable_stf_fading = false;
  bool enable_adaptive_q = false;
  bool enable_angle_dynamic_r = false;

  // 1. Same-frame Strong Tracking Filter (STF) + 3-tier Mahalanobis gating
  double nis_adapt_thresh = 0.35;
  double gate_reject_thresh = 25.0;
  double max_fading_factor = 2.0;
  int max_consecutive_rejects = 3;

  // 2. Cross-frame hysteresis adaptive process noise Q
  double nis_enter_thresh = 0.10;
  double nis_exit_thresh = 0.04;
  int nis_enter_frames = 2;
  double max_q_scale = 35.0;
  double q_decay_gamma = 0.90;

  // 3. Viewing-angle dynamic observation noise R
  double angle_deadzone_deg = 30.0;
  double angle_clamp_deg = 75.0;
  double angle_k_dist = 3.9;
  double angle_k_yaw = 6.0;
  double max_angle_r_scale = 25.0;

  // State indices scaled by STF congruence transform P' = D * P * D.
  // Injected by caller (e.g., Target scales kinematics {0..7}, strictly locking geometry {8..10}).
  std::vector<int> fading_state_indices{};

  void validate() const;
};

struct EkfDebugInfo
{
  Eigen::VectorXd innovation;      // Prior innovation y = z - h(x_{k|k-1})
  double nis = 0.0;                // Prior Mahalanobis distance d^2 = y^T S^{-1} y
  double fading_factor = 1.0;      // Same-frame STF fading factor lambda
  double q_scale = 1.0;            // Cross-frame adaptive Q scale alpha
  double angle_r_scale_dist = 1.0; // Viewing-angle R scale for distance
  double angle_r_scale_yaw = 1.0;  // Viewing-angle R scale for armor yaw
  bool gate_rejected = false;      // Current frame hard-rejected as outlier
  bool deadlock_released = false;  // Consecutive rejects reached N and forced release
  int consecutive_rejects = 0;     // Current consecutive outlier reject counter
  Eigen::Vector3d v_est = Eigen::Vector3d::Zero();
  double omega_est = 0.0;
};

class ExtendedKalmanFilter
{
public:
  Eigen::VectorXd x;
  Eigen::MatrixXd P;

  ExtendedKalmanFilter() = default;

  ExtendedKalmanFilter(
    const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a + b; },
    const EkfAdaptiveConfig & adaptive_cfg = {});

  Eigen::VectorXd predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q);

  Eigen::VectorXd predict(
    const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f);

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
    std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract =
      [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) { return a - b; });

  double q_scale() const { return adaptive_cfg_.enable_adaptive_q ? q_scale_ : 1.0; }
  const EkfDebugInfo & debug_info() const { return debug_info_; }
  const EkfAdaptiveConfig & adaptive_config() const { return adaptive_cfg_; }
  void record_angle_r_scales(double dist_scale, double yaw_scale);

  std::map<std::string, double> data;  // 卡方检验与自适应调试数据
  std::deque<int> recent_nis_failures{0};
  size_t window_size = 100;
  double last_nis = 0.0;

private:
  void sync_debug_data();

  Eigen::MatrixXd I;
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add;

  EkfAdaptiveConfig adaptive_cfg_{};
  EkfDebugInfo debug_info_{};
  double q_scale_ = 1.0;
  int consecutive_rejects_ = 0;
  int nis_enter_streak_ = 0;
  double peak_enter_nis_ = 0.0;

  int nees_count_ = 0;
  int nis_count_ = 0;
  int total_count_ = 0;
};

}  // namespace tools

#endif  // TOOLS__EXTENDED_KALMAN_FILTER_HPP