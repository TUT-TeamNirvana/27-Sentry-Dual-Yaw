#include "extended_kalman_filter.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <numeric>
#include <stdexcept>

namespace tools
{
namespace
{
constexpr double kLdltMinPivot = 1e-12;

double compute_quadratic_ldlt(const Eigen::VectorXd & v, const Eigen::MatrixXd & M)
{
  if (!v.allFinite() || !M.allFinite()) {
    return std::numeric_limits<double>::infinity();
  }
  const Eigen::MatrixXd sym = 0.5 * (M + M.transpose());
  Eigen::LDLT<Eigen::MatrixXd> ldlt(sym);
  if (ldlt.info() != Eigen::Success || !ldlt.vectorD().allFinite() ||
      !(ldlt.vectorD().array() > kLdltMinPivot).all()) {
    return std::numeric_limits<double>::infinity();
  }
  const Eigen::VectorXd solved = ldlt.solve(v);
  if (!solved.allFinite()) {
    return std::numeric_limits<double>::infinity();
  }
  const double quad = v.dot(solved);
  if (!std::isfinite(quad) || quad < 0.0) {
    return std::numeric_limits<double>::infinity();
  }
  return quad;
}
}  // namespace

void EkfAdaptiveConfig::validate() const
{
  if (!std::isfinite(nis_adapt_thresh) || nis_adapt_thresh <= 0.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'nis_adapt_thresh' must be finite and > 0");
  }
  if (!std::isfinite(gate_reject_thresh) || gate_reject_thresh <= nis_adapt_thresh) {
    throw std::invalid_argument(
      "EkfAdaptiveConfig 'gate_reject_thresh' must be finite and > nis_adapt_thresh");
  }
  if (!std::isfinite(max_fading_factor) || max_fading_factor < 1.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'max_fading_factor' must be finite and >= 1.0");
  }
  if (max_consecutive_rejects < 1) {
    throw std::invalid_argument("EkfAdaptiveConfig 'max_consecutive_rejects' must be >= 1");
  }
  if (!std::isfinite(nis_exit_thresh) || nis_exit_thresh < 0.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'nis_exit_thresh' must be finite and >= 0");
  }
  if (!std::isfinite(nis_enter_thresh) || nis_enter_thresh <= nis_exit_thresh) {
    throw std::invalid_argument(
      "EkfAdaptiveConfig 'nis_enter_thresh' must be finite and > nis_exit_thresh");
  }
  if (nis_enter_frames < 1) {
    throw std::invalid_argument("EkfAdaptiveConfig 'nis_enter_frames' must be >= 1");
  }
  if (!std::isfinite(max_q_scale) || max_q_scale < 1.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'max_q_scale' must be finite and >= 1.0");
  }
  if (!std::isfinite(q_decay_gamma) || q_decay_gamma <= 0.0 || q_decay_gamma >= 1.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'q_decay_gamma' must be finite and in (0, 1)");
  }
  if (!std::isfinite(angle_deadzone_deg) || angle_deadzone_deg < 0.0 ||
      angle_deadzone_deg >= 89.0) {
    throw std::invalid_argument(
      "EkfAdaptiveConfig 'angle_deadzone_deg' must be finite and in [0, 89)");
  }
  if (!std::isfinite(angle_clamp_deg) || angle_clamp_deg <= angle_deadzone_deg ||
      angle_clamp_deg >= 89.0) {
    throw std::invalid_argument(
      "EkfAdaptiveConfig 'angle_clamp_deg' must be finite and in (angle_deadzone_deg, 89)");
  }
  if (!std::isfinite(angle_k_dist) || angle_k_dist < 0.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'angle_k_dist' must be finite and >= 0");
  }
  if (!std::isfinite(angle_k_yaw) || angle_k_yaw < 0.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'angle_k_yaw' must be finite and >= 0");
  }
  if (!std::isfinite(max_angle_r_scale) || max_angle_r_scale < 1.0) {
    throw std::invalid_argument("EkfAdaptiveConfig 'max_angle_r_scale' must be finite and >= 1.0");
  }
  for (int idx : fading_state_indices) {
    if (idx < 0) {
      throw std::invalid_argument("EkfAdaptiveConfig 'fading_state_indices' must be >= 0");
    }
  }
}

ExtendedKalmanFilter::ExtendedKalmanFilter(
  const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> x_add,
  const EkfAdaptiveConfig & adaptive_cfg)
: x(x0),
  P(P0),
  I(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())),
  x_add(x_add),
  adaptive_cfg_(adaptive_cfg)
{
  adaptive_cfg_.validate();
  for (int idx : adaptive_cfg_.fading_state_indices) {
    if (idx >= x0.rows()) {
      throw std::invalid_argument("EkfAdaptiveConfig 'fading_state_indices' out of state bounds");
    }
  }

  data["residual_yaw"] = 0.0;
  data["residual_pitch"] = 0.0;
  data["residual_distance"] = 0.0;
  data["residual_angle"] = 0.0;
  data["nis"] = 0.0;
  data["nees"] = 0.0;
  data["nis_fail"] = 0.0;
  data["nees_fail"] = 0.0;
  data["recent_nis_failures"] = 0.0;

  sync_debug_data();
}

void ExtendedKalmanFilter::record_angle_r_scales(double dist_scale, double yaw_scale)
{
  debug_info_.angle_r_scale_dist = std::isfinite(dist_scale) ? dist_scale : 1.0;
  debug_info_.angle_r_scale_yaw = std::isfinite(yaw_scale) ? yaw_scale : 1.0;
  data["angle_r_scale_dist"] = debug_info_.angle_r_scale_dist;
  data["angle_r_scale_yaw"] = debug_info_.angle_r_scale_yaw;
}

void ExtendedKalmanFilter::sync_debug_data()
{
  if (x.size() >= 8) {
    debug_info_.v_est = Eigen::Vector3d(x[1], x[3], x[5]);
    debug_info_.omega_est = x[7];
  } else {
    debug_info_.v_est = Eigen::Vector3d::Zero();
    debug_info_.omega_est = 0.0;
  }

  const auto & y = debug_info_.innovation;
  data["innovation_yaw"] = (y.size() > 0 && std::isfinite(y[0])) ? y[0] : 0.0;
  data["innovation_pitch"] = (y.size() > 1 && std::isfinite(y[1])) ? y[1] : 0.0;
  data["innovation_distance"] = (y.size() > 2 && std::isfinite(y[2])) ? y[2] : 0.0;
  data["innovation_angle"] = (y.size() > 3 && std::isfinite(y[3])) ? y[3] : 0.0;
  data["prior_nis"] = std::isfinite(debug_info_.nis) ? debug_info_.nis : 0.0;
  data["fading_factor"] = debug_info_.fading_factor;
  data["q_scale"] = debug_info_.q_scale;
  data["angle_r_scale_dist"] = debug_info_.angle_r_scale_dist;
  data["angle_r_scale_yaw"] = debug_info_.angle_r_scale_yaw;
  data["gate_rejected"] = debug_info_.gate_rejected ? 1.0 : 0.0;
  data["deadlock_released"] = debug_info_.deadlock_released ? 1.0 : 0.0;
  data["consecutive_rejects"] = static_cast<double>(debug_info_.consecutive_rejects);
  data["v_est_x"] = debug_info_.v_est[0];
  data["v_est_y"] = debug_info_.v_est[1];
  data["v_est_z"] = debug_info_.v_est[2];
  data["v_est_norm"] = debug_info_.v_est.norm();
  data["omega_est"] = debug_info_.omega_est;
}

Eigen::VectorXd ExtendedKalmanFilter::predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
{
  return predict(F, Q, [&](const Eigen::VectorXd & x) { return F * x; });
}

Eigen::VectorXd ExtendedKalmanFilter::predict(
  const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> f)
{
  if (!F.allFinite() || !Q.allFinite()) {
    return x;
  }
  P = F * P * F.transpose() + Q;
  if (adaptive_cfg_.enable_stf_fading || adaptive_cfg_.enable_adaptive_q) {
    P = 0.5 * (P + P.transpose());
  }
  x = f(x);
  return x;
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  return update(z, H, R, [&](const Eigen::VectorXd & x) { return H * x; }, z_subtract);
}

Eigen::VectorXd ExtendedKalmanFilter::update(
  const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &)> h,
  std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)> z_subtract)
{
  // Reject non-finite measurement or matrix inputs before touching state or covariance.
  if (!z.allFinite() || !H.allFinite() || !R.allFinite() || !x.allFinite() || !P.allFinite()) {
    debug_info_.innovation = Eigen::VectorXd::Zero(z.size());
    debug_info_.nis = std::numeric_limits<double>::infinity();
    debug_info_.fading_factor = 1.0;
    debug_info_.q_scale = q_scale();
    debug_info_.gate_rejected = true;
    debug_info_.deadlock_released = false;
    debug_info_.consecutive_rejects = consecutive_rejects_;
    sync_debug_data();
    return x;
  }

  Eigen::VectorXd x_prior = x;
  const Eigen::VectorXd y_prior = z_subtract(z, h(x_prior));
  if (!y_prior.allFinite()) {
    debug_info_.innovation = Eigen::VectorXd::Zero(z.size());
    debug_info_.nis = std::numeric_limits<double>::infinity();
    debug_info_.fading_factor = 1.0;
    debug_info_.q_scale = q_scale();
    debug_info_.gate_rejected = true;
    debug_info_.deadlock_released = false;
    debug_info_.consecutive_rejects = consecutive_rejects_;
    sync_debug_data();
    return x;
  }

  const Eigen::MatrixXd S_prior = H * P * H.transpose() + R;
  const double prior_nis = compute_quadratic_ldlt(y_prior, S_prior);

  debug_info_.innovation = y_prior;
  debug_info_.nis = prior_nis;
  debug_info_.fading_factor = 1.0;
  debug_info_.gate_rejected = false;
  debug_info_.deadlock_released = false;

  const bool adaptive_active = adaptive_cfg_.enable_stf_fading || adaptive_cfg_.enable_adaptive_q;

  if (!adaptive_active) {
    // Legacy path: bit-for-bit identical update math when STF & adaptive Q are disabled.
    Eigen::MatrixXd K = P * H.transpose() * (H * P * H.transpose() + R).inverse();

    // Stable Computation of the Posterior Covariance
    // https://github.com/rlabbe/Kalman-and-Bayesian-Filters-in-Python/blob/master/07-Kalman-Filter-Math.ipynb
    P = (I - K * H) * P * (I - K * H).transpose() + K * R * K.transpose();

    x = x_add(x, K * y_prior);

    /// 卡方检验
    Eigen::VectorXd residual = z_subtract(z, h(x));
    Eigen::MatrixXd S = H * P * H.transpose() + R;
    double nis = residual.transpose() * S.inverse() * residual;
    double nees = (x - x_prior).transpose() * P.inverse() * (x - x_prior);

    // 卡方检验阈值（自由度=4，上尾置信水平95%）
    constexpr double nis_threshold = 9.488;
    constexpr double nees_threshold = 0.711;

    if (nis > nis_threshold) nis_count_++, data["nis_fail"] = 1;
    if (nees > nees_threshold) nees_count_++, data["nees_fail"] = 1;
    total_count_++;
    last_nis = nis;

    recent_nis_failures.push_back(nis > nis_threshold ? 1 : 0);
    if (recent_nis_failures.size() > window_size) {
      recent_nis_failures.pop_front();
    }

    int recent_failures = std::accumulate(recent_nis_failures.begin(), recent_nis_failures.end(), 0);
    double recent_rate = static_cast<double>(recent_failures) / recent_nis_failures.size();

    if (residual.size() > 0) data["residual_yaw"] = residual[0];
    if (residual.size() > 1) data["residual_pitch"] = residual[1];
    if (residual.size() > 2) data["residual_distance"] = residual[2];
    if (residual.size() > 3) data["residual_angle"] = residual[3];
    data["nis"] = nis;
    data["nees"] = nees;
    data["recent_nis_failures"] = recent_rate;

    debug_info_.q_scale = 1.0;
    debug_info_.consecutive_rejects = 0;
    sync_debug_data();
    return x;
  }

  // Adaptive path: 3-tier Mahalanobis gating + same-frame STF + cross-frame hysteresis Q.
  double fading_factor = 1.0;
  bool deadlock_released = false;

  if (adaptive_cfg_.enable_stf_fading) {
    if (!std::isfinite(prior_nis)) {
      debug_info_.q_scale = q_scale();
      debug_info_.gate_rejected = true;
      debug_info_.consecutive_rejects = consecutive_rejects_;
      sync_debug_data();
      return x;
    }

    if (prior_nis > adaptive_cfg_.gate_reject_thresh) {
      if (consecutive_rejects_ < adaptive_cfg_.max_consecutive_rejects) {
        // Tier 1: Hard-skip outlier update (zero state/Q contamination, do not log NIS failure).
        consecutive_rejects_++;
        debug_info_.q_scale = q_scale();
        debug_info_.gate_rejected = true;
        debug_info_.deadlock_released = false;
        debug_info_.consecutive_rejects = consecutive_rejects_;
        sync_debug_data();
        return x;
      }
      // Deadlock guard: after N consecutive rejects, treat as real aggressive maneuver.
      consecutive_rejects_ = 0;
      deadlock_released = true;
      fading_factor = adaptive_cfg_.max_fading_factor;
    } else if (prior_nis > adaptive_cfg_.nis_adapt_thresh) {
      // Tier 2: Same-frame Strong Tracking fading.
      consecutive_rejects_ = 0;
      fading_factor = std::clamp(
        prior_nis / adaptive_cfg_.nis_adapt_thresh, 1.0, adaptive_cfg_.max_fading_factor);
    } else {
      // Tier 3: Steady state.
      consecutive_rejects_ = 0;
      fading_factor = 1.0;
    }
  }

  // SPD-preserving congruence transform P_eff = D(lambda) * P * D(lambda) on kinematic block only.
  Eigen::MatrixXd P_eff = P;
  if (adaptive_cfg_.enable_stf_fading && fading_factor > 1.0 &&
      !adaptive_cfg_.fading_state_indices.empty()) {
    Eigen::VectorXd diag = Eigen::VectorXd::Ones(P.rows());
    const double sqrt_lambda = std::sqrt(fading_factor);
    for (int idx : adaptive_cfg_.fading_state_indices) {
      if (idx >= 0 && idx < P.rows()) {
        diag[idx] = sqrt_lambda;
      }
    }
    P_eff = diag.asDiagonal() * P * diag.asDiagonal();
    P_eff = 0.5 * (P_eff + P_eff.transpose());
  }

  Eigen::MatrixXd S_eff = H * P_eff * H.transpose() + R;
  S_eff = 0.5 * (S_eff + S_eff.transpose());
  Eigen::LDLT<Eigen::MatrixXd> ldlt_eff(S_eff);
  if (ldlt_eff.info() != Eigen::Success || !ldlt_eff.vectorD().allFinite() ||
      !(ldlt_eff.vectorD().array() > kLdltMinPivot).all()) {
    debug_info_.q_scale = q_scale();
    debug_info_.gate_rejected = true;
    debug_info_.consecutive_rejects = consecutive_rejects_;
    sync_debug_data();
    return x;
  }

  // K = P_eff * H^T * S_eff^{-1} = (S_eff^{-1} * (H * P_eff))^T
  const Eigen::MatrixXd K = ldlt_eff.solve(H * P_eff).transpose();
  if (!K.allFinite()) {
    debug_info_.q_scale = q_scale();
    debug_info_.gate_rejected = true;
    debug_info_.consecutive_rejects = consecutive_rejects_;
    sync_debug_data();
    return x;
  }

  const Eigen::MatrixXd I_KH = I - K * H;
  Eigen::MatrixXd P_post = I_KH * P_eff * I_KH.transpose() + K * R * K.transpose();
  P_post = 0.5 * (P_post + P_post.transpose());
  const Eigen::VectorXd x_post = x_add(x_prior, K * y_prior);
  if (!x_post.allFinite() || !P_post.allFinite()) {
    debug_info_.q_scale = q_scale();
    debug_info_.gate_rejected = true;
    debug_info_.consecutive_rejects = consecutive_rejects_;
    sync_debug_data();
    return x;
  }

  P = P_post;
  x = x_post;

  // Cross-frame hysteresis adaptive Q update (only on accepted updates).
  if (adaptive_cfg_.enable_adaptive_q) {
    if (deadlock_released) {
      nis_enter_streak_ = adaptive_cfg_.nis_enter_frames;
      peak_enter_nis_ = prior_nis;
      q_scale_ = adaptive_cfg_.max_q_scale;
    } else if (std::isfinite(prior_nis) && prior_nis > adaptive_cfg_.nis_enter_thresh) {
      nis_enter_streak_++;
      peak_enter_nis_ = std::max(peak_enter_nis_, prior_nis);
      if (nis_enter_streak_ >= adaptive_cfg_.nis_enter_frames) {
        const double ratio = std::max(1.0, prior_nis / adaptive_cfg_.nis_enter_thresh);
        const double peak_ratio = std::max(1.0, peak_enter_nis_ / adaptive_cfg_.nis_enter_thresh);
        // Sustained maneuver frames ramp q_scale_ multiplicatively up to max_q_scale.
        const double ramped = std::max(q_scale_ * std::max(1.25, ratio), peak_ratio);
        q_scale_ = std::clamp(ramped, 1.0, adaptive_cfg_.max_q_scale);
      }
    } else if (std::isfinite(prior_nis) && prior_nis < adaptive_cfg_.nis_exit_thresh) {
      nis_enter_streak_ = 0;
      peak_enter_nis_ = 0.0;
      q_scale_ = std::max(1.0, q_scale_ * adaptive_cfg_.q_decay_gamma);
      if (q_scale_ < 1.0 + 1e-6) {
        q_scale_ = 1.0;
      }
    } else {
      // Hysteresis deadband [nis_exit_thresh, nis_enter_thresh]: hold current q_scale_.
      nis_enter_streak_ = 0;
      peak_enter_nis_ = 0.0;
    }
  }

  /// Post-fit chi-square compatibility diagnostics
  const Eigen::VectorXd residual = z_subtract(z, h(x));
  const Eigen::MatrixXd S_post = H * P * H.transpose() + R;
  double nis = compute_quadratic_ldlt(residual, S_post);
  if (!std::isfinite(nis)) nis = 0.0;
  double nees = compute_quadratic_ldlt(x - x_prior, P);
  if (!std::isfinite(nees)) nees = 0.0;

  constexpr double nis_threshold = 9.488;
  constexpr double nees_threshold = 0.711;

  if (nis > nis_threshold) nis_count_++, data["nis_fail"] = 1;
  if (nees > nees_threshold) nees_count_++, data["nees_fail"] = 1;
  total_count_++;
  last_nis = nis;

  recent_nis_failures.push_back(nis > nis_threshold ? 1 : 0);
  if (recent_nis_failures.size() > window_size) {
    recent_nis_failures.pop_front();
  }

  int recent_failures = std::accumulate(recent_nis_failures.begin(), recent_nis_failures.end(), 0);
  double recent_rate = static_cast<double>(recent_failures) / recent_nis_failures.size();

  if (residual.size() > 0) data["residual_yaw"] = residual[0];
  if (residual.size() > 1) data["residual_pitch"] = residual[1];
  if (residual.size() > 2) data["residual_distance"] = residual[2];
  if (residual.size() > 3) data["residual_angle"] = residual[3];
  data["nis"] = nis;
  data["nees"] = nees;
  data["recent_nis_failures"] = recent_rate;

  debug_info_.fading_factor = fading_factor;
  debug_info_.q_scale = q_scale();
  debug_info_.gate_rejected = false;
  debug_info_.deadlock_released = deadlock_released;
  debug_info_.consecutive_rejects = consecutive_rejects_;
  sync_debug_data();

  return x;
}

}  // namespace tools