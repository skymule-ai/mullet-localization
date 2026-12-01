// Converts an estimator's ROS odometry into PX4's external-vision convention.
//
// ROS (REP 103): the estimator's world frame is gravity-aligned and z-up with an arbitrary heading,
// its body frame is FLU, and the twist is expressed in the body (child) frame. PX4: world FRD with
// an arbitrary heading and z down, body FRD. Both flips are the same 180 degree rotation about x.
//
// Quaternions are Hamiltonian, body to world, as in px4_msgs/VehicleOdometry.q (which stores w, x,
// y, z; Eigen stores x, y, z, w). No ROS includes, so the tests need only Eigen.
#pragma once

#include <array>

#include <Eigen/Geometry>

namespace mullet_localization
{

// The same vector with world and body flipped about x: FLU -> FRD.
Eigen::Vector3d fluToFrd(const Eigen::Vector3d & v);

// The same attitude with both the world and the body frame flipped about x.
Eigen::Quaterniond fluToFrd(const Eigen::Quaterniond & q);

struct Px4Odometry
{
  Eigen::Vector3d position;          // base_link in world FRD, m
  Eigen::Quaterniond q;              // base_link (FRD) to world FRD
  Eigen::Vector3d velocity;          // base_link, in world FRD, m/s
  Eigen::Vector3d angular_velocity;  // in base_link FRD, rad/s
};

// Pose and twist of the estimator body -> pose and twist of base_link, PX4 frames.
//
//   p, q:          estimator body pose in its world frame (FLU world, FLU body)
//   v_body, w_body: linear and angular velocity of the estimator body, in the body frame
//   body_t_base, body_q_base: pose of base_link (PX4's body) in the estimator body frame,
//                  body_q_base unit length
//
// The lever arm is applied here, so EKF2_EV_POS_X/Y/Z must stay 0.
Px4Odometry toPx4(
  const Eigen::Vector3d & p, const Eigen::Quaterniond & q,
  const Eigen::Vector3d & v_body, const Eigen::Vector3d & w_body,
  const Eigen::Vector3d & body_t_base, const Eigen::Quaterniond & body_q_base);

struct Variances
{
  Eigen::Vector3d position;
  Eigen::Vector3d orientation;
  Eigen::Vector3d velocity;
};

// Diagonal variances from ROS 6x6 row-major covariances (nav_msgs/Odometry's std::array<double, 36>).
// The x flip keeps a diagonal diagonal. The extrinsic rotation and the body-to-world rotation of
// the velocity do not, so orientation and velocity use the largest axis for all three.
// ponytail: conservative max, rotate the full 3x3 blocks if EV fusion turns out over-cautious.
Variances variances(const std::array<double, 36> & pose_cov, const std::array<double, 36> & twist_cov);

}  // namespace mullet_localization
