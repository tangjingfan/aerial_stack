// Follows the planned B-spline with velocity commands.
//
// in:  planning/bspline, state_estimation (nav_msgs/Odometry)
// out: cmd_vel (geometry_msgs/TwistStamped): linear x y z and yaw rate, in the
//      yaw-aligned vehicle frame

#include <algorithm>
#include <cmath>
#include <memory>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>

#include "ego_bspline_opt/uniform_bspline.h"
#include "ego_traj_utils/msg/bspline.hpp"

class CmdVelController : public rclcpp::Node
{
public:
  CmdVelController() : Node("cmd_vel_controller")
  {
    time_forward_ = declare_parameter("time_forward", 1.0);
    kp_pos_ = declare_parameter("kp_pos", 1.5);
    kp_yaw_ = declare_parameter("kp_yaw", 2.0);
    max_vel_xy_ = declare_parameter("max_vel_xy", 2.5);
    max_vel_z_ = declare_parameter("max_vel_z", 1.5);
    max_yaw_rate_ = declare_parameter("max_yaw_rate", 1.5);
    odom_timeout_ = declare_parameter("odom_timeout", 0.5);

    bspline_sub_ = create_subscription<ego_traj_utils::msg::Bspline>(
        "planning/bspline", 10,
        [this](const ego_traj_utils::msg::Bspline::ConstSharedPtr msg) { bsplineCallback(*msg); });
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
        "state_estimation", 5,
        [this](const nav_msgs::msg::Odometry::ConstSharedPtr msg) { odomCallback(*msg); });
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 5);
    timer_ = create_wall_timer(std::chrono::milliseconds(20), [this]() { publishCommand(); });
  }

private:
  void bsplineCallback(const ego_traj_utils::msg::Bspline &msg)
  {
    Eigen::MatrixXd points(3, msg.pos_pts.size());
    for (size_t i = 0; i < msg.pos_pts.size(); ++i)
      points.col(i) << msg.pos_pts[i].x, msg.pos_pts[i].y, msg.pos_pts[i].z;
    Eigen::VectorXd knots(msg.knots.size());
    for (size_t i = 0; i < msg.knots.size(); ++i)
      knots(i) = msg.knots[i];

    ego_planner::UniformBspline position(points, msg.order, 0.1);
    position.setKnot(knots);
    traj_ = {position, position.getDerivative()};
    duration_ = traj_[0].getTimeSum();
    start_time_ = msg.start_time;
  }

  void odomCallback(const nav_msgs::msg::Odometry &msg)
  {
    const auto &p = msg.pose.pose.position;
    const auto &q = msg.pose.pose.orientation;
    position_ << p.x, p.y, p.z;
    yaw_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    odom_time_ = now();
    have_odom_ = true;
  }

  void publishCommand()
  {
    if (traj_.empty() || !have_odom_)
      return;

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = "vehicle";

    if ((now() - odom_time_).seconds() > odom_timeout_)
    {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000, "Odometry lost, stop");
      cmd_pub_->publish(cmd);
      return;
    }

    const double t = std::clamp((now() - start_time_).seconds(), 0.0, duration_);
    const Eigen::Vector3d target = traj_[0].evaluateDeBoorT(t);
    Eigen::Vector3d velocity = kp_pos_ * (target - position_);
    if (t < duration_)
      velocity += traj_[1].evaluateDeBoorT(t);

    const double speed_xy = velocity.head<2>().norm();
    if (speed_xy > max_vel_xy_)
      velocity.head<2>() *= max_vel_xy_ / speed_xy;
    velocity.z() = std::clamp<double>(velocity.z(), -max_vel_z_, max_vel_z_);

    // look along the path, and keep the heading at its end or when flying straight up or down
    const Eigen::Vector3d ahead =
        traj_[0].evaluateDeBoorT(std::min(t + time_forward_, duration_)) - target;
    if (ahead.head<2>().norm() > 0.1)
      cmd.twist.angular.z = std::clamp(
          kp_yaw_ * std::remainder(std::atan2(ahead.y(), ahead.x()) - yaw_, 2.0 * M_PI),
          -max_yaw_rate_, max_yaw_rate_);

    cmd.twist.linear.x = std::cos(yaw_) * velocity.x() + std::sin(yaw_) * velocity.y();
    cmd.twist.linear.y = -std::sin(yaw_) * velocity.x() + std::cos(yaw_) * velocity.y();
    cmd.twist.linear.z = velocity.z();
    cmd_pub_->publish(cmd);
  }

  rclcpp::Subscription<ego_traj_utils::msg::Bspline>::SharedPtr bspline_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double time_forward_, kp_pos_, kp_yaw_, max_vel_xy_, max_vel_z_, max_yaw_rate_, odom_timeout_;
  std::vector<ego_planner::UniformBspline> traj_; // position, velocity
  double duration_{0.0};
  rclcpp::Time start_time_{0, 0, RCL_ROS_TIME}, odom_time_{0, 0, RCL_ROS_TIME};
  Eigen::Vector3d position_{Eigen::Vector3d::Zero()};
  double yaw_{0.0};
  bool have_odom_{false};
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelController>());
  rclcpp::shutdown();
  return 0;
}
