// localization/odometry (nav_msgs/Odometry) -> px4_msgs/VehicleOdometry for EKF2 external vision.
//
// Whatever backend runs remaps its output to localization/odometry, so this is the only node that
// knows PX4. It is also the only /fmu/in writer outside mullet_core, and writes one topic.
//
// publish_to_px4 false (default, shadow mode): the converted message goes to
// localization/vehicle_odometry, so a bag holds exactly what PX4 would have fused.
// publish_to_px4 true: it goes to px4_topic. EKF2_EV_CTRL decides whether PX4 fuses it.
//
// pose_frame frd (default): the estimator's heading is arbitrary. EKF2 learns its rotation to NED
// while GNSS and compass are fused, and refuses vision yaw while GNSS is. pose_frame ned: the
// estimator's heading is taken as north, so EKF2 can align its heading on vision yaw
// (ev_yaw_control.cpp sets yaw_align only for NED). Only for flying with neither GNSS nor compass
// (mullet-px4 profile indoor).
//
// Either way a DivergenceGuard (guard.hpp) checks every sample first, against kinematic limits and
// GNSS speed (fmu/out/vehicle_gps_position). On its first failure the bridge stops publishing until
// it is restarted, so PX4 drops vision fusion instead of resetting to a diverged estimator.

#include <array>
#include <format>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>

#include "mullet_localization/frames.hpp"
#include "mullet_localization/guard.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "px4_msgs/msg/sensor_gps.hpp"
#include "px4_msgs/msg/vehicle_odometry.hpp"

using Odometry = nav_msgs::msg::Odometry;
using SensorGps = px4_msgs::msg::SensorGps;
using VehicleOdometry = px4_msgs::msg::VehicleOdometry;

namespace mullet_localization
{

namespace
{

std::array<float, 3> f32(const Eigen::Vector3d & v)
{
  return {static_cast<float>(v.x()), static_cast<float>(v.y()), static_cast<float>(v.z())};
}

}  // namespace

class Px4EvBridge : public rclcpp::Node
{
public:
  Px4EvBridge()
  : Node("px4_ev_bridge")
  {
    const bool publish_to_px4 = declare_parameter("publish_to_px4", false);
    const auto px4_topic =
      declare_parameter<std::string>("px4_topic", "/fmu/in/vehicle_visual_odometry");
    guard_ = DivergenceGuard(GuardLimits{.max_speed = declare_parameter("max_speed", 10.0)});

    const auto t = declare_parameter("body_t_base", std::vector<double>{0.0, 0.0, 0.0});
    const auto q = declare_parameter("body_q_base", std::vector<double>{1.0, 0.0, 0.0, 0.0});
    if (t.size() != 3) {
      throw std::invalid_argument("body_t_base must have 3 elements");
    }
    if (q.size() != 4) {
      throw std::invalid_argument("body_q_base must have 4 elements");
    }
    body_t_base_ = Eigen::Vector3d(t[0], t[1], t[2]);
    body_q_base_ = Eigen::Quaterniond(q[0], q[1], q[2], q[3]).normalized();  // w, x, y, z

    const auto frame = declare_parameter<std::string>("pose_frame", "frd");
    if (frame == "frd") {
      pose_frame_ = VehicleOdometry::POSE_FRAME_FRD;
      velocity_frame_ = VehicleOdometry::VELOCITY_FRAME_FRD;
    } else if (frame == "ned") {
      pose_frame_ = VehicleOdometry::POSE_FRAME_NED;
      velocity_frame_ = VehicleOdometry::VELOCITY_FRAME_NED;
    } else {
      throw std::invalid_argument(std::format("pose_frame '{}': frd or ned", frame));
    }

    // mullet_core's px4Qos(): best effort, transient local, keep last 1.
    const auto px4_qos = rclcpp::QoS(1).best_effort().transient_local();
    pub_ = create_publisher<VehicleOdometry>(
      publish_to_px4 ? px4_topic : "localization/vehicle_odometry", px4_qos);
    odom_sub_ = create_subscription<Odometry>(
      "localization/odometry", rclcpp::SensorDataQoS(),
      [this](const Odometry & msg) {onOdometry(msg);});
    gps_sub_ = create_subscription<SensorGps>(
      "fmu/out/vehicle_gps_position", rclcpp::SensorDataQoS(),
      [this](const SensorGps & msg) {onGps(msg);});

    RCLCPP_INFO(
      get_logger(), "localization/odometry -> %s (pose_frame %s)%s",
      pub_->get_topic_name(), frame.c_str(),
      publish_to_px4 ? "" : " (shadow mode, PX4 gets nothing)");
  }

private:
  Eigen::Vector3d body_t_base_;
  Eigen::Quaterniond body_q_base_;
  DivergenceGuard guard_;
  std::uint8_t pose_frame_;
  std::uint8_t velocity_frame_;
  rclcpp::Publisher<VehicleOdometry>::SharedPtr pub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<SensorGps>::SharedPtr gps_sub_;

  void onGps(const SensorGps & msg)
  {
    guard_.gps(
      now().seconds(), msg.vel_n_m_s, msg.vel_e_m_s, msg.s_variance_m_s,
      msg.vel_ned_valid && msg.fix_type >= 3);
  }

  void onOdometry(const Odometry & msg)
  {
    const auto & pose = msg.pose.pose;
    const auto & twist = msg.twist.twist;
    const Px4Odometry px4 = toPx4(
      {pose.position.x, pose.position.y, pose.position.z},
      {pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z},
      {twist.linear.x, twist.linear.y, twist.linear.z},
      {twist.angular.x, twist.angular.y, twist.angular.z},
      body_t_base_, body_q_base_);
    const Variances var = variances(msg.pose.covariance, msg.twist.covariance);
    const int64_t stamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();

    const bool tripped = guard_.reason().has_value();
    if (!guard_.check(now().seconds(), stamp_ns * 1e-9, px4.position, px4.velocity)) {
      if (!guard_.reason()) {  // warming up: a stamp off the clock, dropped
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 5000,
          "waiting for sample stamps within 1 s of now (NTP / gPTP sync): stamp %+.2f s from now",
          now().seconds() - stamp_ns * 1e-9);  // same sign as the guard's reason
      } else if (!tripped) {
        RCLCPP_ERROR(
          get_logger(), "estimator looks diverged (%s): no longer publishing; "
          "restart the estimator and this bridge with the drone still",
          guard_.reason()->c_str());
      }
      return;
    }

    VehicleOdometry out;
    // Agent (ROS) time; PX4 converts it with UXRCE_DDS_SYNCT=1, the default.
    out.timestamp = now().nanoseconds() / 1000;
    out.timestamp_sample = stamp_ns / 1000;
    out.pose_frame = pose_frame_;
    out.position = f32(px4.position);
    out.q = {
      static_cast<float>(px4.q.w()), static_cast<float>(px4.q.x()),
      static_cast<float>(px4.q.y()), static_cast<float>(px4.q.z())};
    out.velocity_frame = velocity_frame_;
    out.velocity = f32(px4.velocity);
    out.angular_velocity = f32(px4.angular_velocity);
    out.position_variance = f32(var.position);
    out.orientation_variance = f32(var.orientation);
    out.velocity_variance = f32(var.velocity);
    // ponytail: never signals estimator resets; count them once a backend exposes its resets.
    out.reset_counter = 0;
    pub_->publish(out);
  }
};

}  // namespace mullet_localization

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mullet_localization::Px4EvBridge>());
  rclcpp::shutdown();
  return 0;
}
