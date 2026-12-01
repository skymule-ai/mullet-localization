// Stops the bridge from feeding PX4 an estimator that has diverged.
//
// EKF2's gates do not protect against this: when external vision keeps failing them, EKF2 resets
// its position and velocity to the vision data (without limit on the ground, 5 times per start in
// the air, and every restart refills the count), even while GNSS is fused. The only safe answer is
// to stop sending: EKF2 then drops all vision fusion ("vision data stopped") and carries on.
//
// A trip latches until the bridge restarts: FAST-LIO does not recover from a divergence on its own,
// it needs `docker compose restart` with the drone still. No ROS includes, so the tests need only
// Eigen.
#pragma once

#include <optional>
#include <string>

#include <Eigen/Core>

namespace mullet_localization
{

struct GuardLimits
{
  double max_speed = 10.0;     // m/s: the drone's envelope plus margin
  double max_lag = 1.0;        // s, |now - sample stamp|: more is a clock jump or a stalled estimator
  double gps_speed_tol = 1.5;  // m/s: allowed |horizontal speed| difference to good GNSS
  double gps_speed_acc = 0.5;  // m/s, GNSS speed accuracy (1 sigma) below which GNSS counts as good
  double gps_hold = 1.0;       // s: the GNSS difference must last this long before it trips
  double step_margin = 0.5;    // m: allowed position step beyond max_speed * dt
  double gps_max_lag = 0.5;    // s: maximum allowed age of GNSS data
};

struct AcceptedSample
{
  double t;
  Eigen::Vector3d p;
};

struct GnssFix
{
  double t;
  double horizontal_speed;
  double speed_accuracy;
};

class DivergenceGuard
{
public:
  explicit DivergenceGuard(GuardLimits limits = {});

  // GNSS velocity (vehicle_gps_position), t on the same clock as check()'s now.
  void gps(double t, double vel_n, double vel_e, double speed_acc, bool valid);

  // A converted sample (base_link, world FRD). false = do not send it. Times in seconds.
  [[nodiscard]] bool check(
    double now, double t_sample, const Eigen::Vector3d & p, const Eigen::Vector3d & v);

  // Why it tripped: set on the first failure, never cleared.
  const std::optional<std::string> & reason() const {return reason_;}

private:
  GuardLimits limits_;
  std::optional<std::string> reason_;
  std::optional<AcceptedSample> previous_;
  std::optional<GnssFix> gnss_;
  std::optional<double> gps_bad_since_;

  std::optional<std::string> fault(double now, double t_sample,
    const Eigen::Vector3d & p, const Eigen::Vector3d & v);
};

}  // namespace mullet_localization
