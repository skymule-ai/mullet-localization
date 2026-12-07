#include "mullet_localization/guard.hpp"

#include <cmath>
#include <format>

namespace mullet_localization
{

DivergenceGuard::DivergenceGuard(GuardLimits limits)
: limits_(limits) {}

void DivergenceGuard::gps(
  double t, double vel_n, double vel_e, double speed_acc, bool valid)
{
  if (valid) {
    gnss_ = GnssFix{t, std::hypot(vel_n, vel_e), speed_acc};
  } else {
    gnss_.reset();
  }
}

std::optional<std::string> DivergenceGuard::fault(
  double now, double t_sample, const Eigen::Vector3d & p, const Eigen::Vector3d & v)
{
  if (!v.allFinite() || !p.allFinite()) {
    return "non-finite pose or velocity";
  }
  const double speed = v.norm();
  if (speed > limits_.max_speed) {
    return std::format("speed {:.2f} m/s > {:g}", speed, limits_.max_speed);
  }
  if (std::abs(now - t_sample) > limits_.max_lag) {
    return std::format(
      "sample stamp {:+.2f} s from now (clock jump or stalled estimator)", now - t_sample);
  }
  if (previous_) {
    const double dt = t_sample - previous_->t;
    if (dt <= 0) {
      return std::format("sample stamp went back {:.3f} s", -dt);
    }
    const double step = (p - previous_->p).norm();
    if (step > limits_.max_speed * dt + limits_.step_margin) {
      return std::format("position jumped {:.2f} m in {:.2f} s", step, dt);
    }
  }
  if (!gnss_ || (now - gnss_->t > limits_.gps_max_lag) || gnss_->speed_accuracy > limits_.gps_speed_acc) {
    gps_bad_since_.reset(); // No usable GNSS data
    return std::nullopt;
  }
  const double gps_speed_diff = std::abs(gnss_->horizontal_speed - v.head<2>().norm());
  if (gps_speed_diff <= limits_.gps_speed_tol) {
    gps_bad_since_.reset();
    return std::nullopt;
  }
  if (!gps_bad_since_) {
    gps_bad_since_ = now;
  }
  if (gps_bad_since_ && (now - *gps_bad_since_ >= limits_.gps_hold)) {
    return std::format(
      "horizontal speed {:.1f} m/s vs GNSS {:.1f} m/s for {:g} s",
      v.head<2>().norm(), gnss_->horizontal_speed, limits_.gps_hold);
  }
  return std::nullopt;
}

bool DivergenceGuard::check(
  double now, double t_sample, const Eigen::Vector3d & p, const Eigen::Vector3d & v)
{
  if (!reason_ && !armed_ &&
    (std::abs(now - t_sample) > limits_.max_lag || (previous_ && t_sample <= previous_->t)))
  {
    previous_.reset();
    good_since_.reset();
    return false;
  }
  if (!reason_) {
    reason_ = fault(now, t_sample, p, v);
  }
  if (!reason_) {
    previous_ = AcceptedSample{t_sample, p};
    if (!good_since_) {
      good_since_ = t_sample;
    }
    armed_ = armed_ || t_sample - *good_since_ >= limits_.warmup;
  }
  return !reason_;
}

}  // namespace mullet_localization
