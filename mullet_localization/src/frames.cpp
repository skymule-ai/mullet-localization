#include "mullet_localization/frames.hpp"

namespace mullet_localization
{

Eigen::Vector3d fluToFrd(const Eigen::Vector3d & v)
{
  return Eigen::Vector3d(v.x(), -v.y(), -v.z());
}

Eigen::Quaterniond fluToFrd(const Eigen::Quaterniond & q)
{
  return {q.w(), q.x(), -q.y(), -q.z()};
}

Px4Odometry toPx4(
  const Eigen::Vector3d & p, const Eigen::Quaterniond & q,
  const Eigen::Vector3d & v_body, const Eigen::Vector3d & w_body,
  const Eigen::Vector3d & body_t_base, const Eigen::Quaterniond & body_q_base)
{
  const Eigen::Vector3d p_base = p + q * body_t_base;
  const Eigen::Quaterniond q_base = q * body_q_base;
  const Eigen::Vector3d v_base = q * (v_body + w_body.cross(body_t_base));
  const Eigen::Vector3d w_base = body_q_base.conjugate() * w_body; // body_q_base base_link -> estimator axes
  Px4Odometry odom;
  odom.position = fluToFrd(p_base);
  odom.q = fluToFrd(q_base);
  odom.velocity = fluToFrd(v_base);
  odom.angular_velocity = fluToFrd(w_base);
  return odom;
}

Variances variances(
  const std::array<double, 36> & pose_cov, const std::array<double, 36> & twist_cov)
{
  using Cov = Eigen::Map<const Eigen::Matrix<double, 6, 6, Eigen::RowMajor>>;
  const Cov pose(pose_cov.data());
  const Cov twist(twist_cov.data());
  Variances var;
  var.position = pose.diagonal().head<3>();
  var.orientation = Eigen::Vector3d::Constant(pose.diagonal().tail<3>().maxCoeff());
  var.velocity = Eigen::Vector3d::Constant(twist.diagonal().head<3>().maxCoeff());
  return var;
}

}  // namespace mullet_localization
