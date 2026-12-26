#include <algorithm>
#include <cmath>
#include <mutex>
#include "travel_direction.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_regulated_pure_pursuit_controller/regulated_pure_pursuit_controller.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace yahboom_path_controller
{
class HeadingController : public nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
{
  double kp_, ki_, kd_;
  double integral_{0.0};
  int last_mode_{0};
  double last_update_{0.0};

  double yawCommand(double error, double measured_rate, int mode)
  {
    const double now = clock_->now().seconds();
    const double dt = now - last_update_;
    // 前进对准、倒车对准和终点调姿的参考方向不同。切换模式或采样间隔异常时清空积分。
    if (mode != last_mode_ || dt <= 0.0 || dt > 0.25) {
      integral_ = 0.0;
    } else {
      const double candidate = integral_ + ki_ * error * dt;
      // 用实测角速度提供阻尼，避免前视点突变时对角度误差求差分产生尖峰。
      const double raw = kp_ * error + candidate - kd_ * measured_rate;
      // 输出饱和时，只允许积分项沿减轻饱和的方向变化。
      if (std::abs(raw) < rotate_to_heading_angular_vel_ || raw * error < 0.0) {
        integral_ = std::clamp(candidate, -rotate_to_heading_angular_vel_, rotate_to_heading_angular_vel_);
      }
    }
    last_mode_ = mode;
    last_update_ = now;
    return std::clamp(kp_ * error + integral_ - kd_ * measured_rate,
      -rotate_to_heading_angular_vel_, rotate_to_heading_angular_vel_);
  }

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    RegulatedPurePursuitController::configure(parent, name, tf, costmap);
    auto node = parent.lock();
    auto gain = [&](const std::string & key, double fallback) {
      const auto param = name + "." + key;
      if (!node->has_parameter(param)) {
        node->declare_parameter(param, fallback);
      }
      return node->get_parameter(param).as_double();
    };
    kp_ = gain("yaw_kp", 2.5);
    ki_ = gain("yaw_ki", 0.15);
    kd_ = gain("yaw_kd", 0.12);
    last_mode_ = 0;
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * checker) override
  {
    std::lock_guard<std::mutex> settings_lock(mutex_);
    std::lock_guard<nav2_costmap_2d::Costmap2D::mutex_t> map_lock(*costmap_->getMutex());
    geometry_msgs::msg::Pose tolerance;
    geometry_msgs::msg::Twist velocity_tolerance;
    if (checker && checker->getTolerances(tolerance, velocity_tolerance)) {
      goal_dist_tol_ = tolerance.position.x;
    }
    auto path = transformGlobalPlan(pose);
    const auto carrot = getLookAheadPoint(getLookAheadDistance(velocity), path);
    carrot_pub_->publish(createCarrotMsg(carrot));
    const auto & point = carrot.pose.position;
    const double distance = std::hypot(point.x, point.y);
    const auto travel = selectTravelDirection(point.x, point.y, allow_reversing_);
    const double heading = travel.heading_error;
    const auto & end = path.poses.back().pose;
    double forward = 0.0;
    double turn = 0.0;
    // 到达位置容差范围后只调整终点朝向。途中则在原地转向和平移之间切换。
    // 转向退出门槛取进入门槛的 60%，防止点云抖动使小车在两种状态间反复切换。
    if (std::hypot(end.position.x, end.position.y) <= goal_dist_tol_) {
      turn = yawCommand(tf2::getYaw(end.orientation), velocity.angular.z, 2);
    } else if (std::abs(heading) >= rotate_to_heading_min_angle_ ||
      (last_mode_ != 0 && std::abs(heading) >= 0.6 * rotate_to_heading_min_angle_)) {
      turn = yawCommand(heading, velocity.angular.z, travel.sign > 0 ? 1 : -1);
    } else {
      // 平移时将曲率用于限速，角速度保持为零，减少差速底盘边走边转造成的打滑。
      const double curvature = distance > 1e-4 ? 2.0 * point.y / (distance * distance) : 0.0;
      // Regulate a speed magnitude before applying the chosen direction.
      double sign = 1.0;
      forward = desired_linear_vel_;
      applyConstraints(curvature, velocity, costAtPose(pose.pose.position.x, pose.pose.position.y),
        path, forward, sign);
      last_mode_ = 0;
      forward = travel.sign * std::min(forward, desired_linear_vel_ * std::cos(heading));
    }
    if (use_collision_detection_ && isCollisionImminent(pose, forward, turn, distance)) {
      throw nav2_core::PlannerException("Heading controller detected a projected collision");
    }
    geometry_msgs::msg::TwistStamped cmd;
    cmd.header = pose.header;
    cmd.twist.linear.x = forward;
    cmd.twist.angular.z = turn;
    return cmd;
  }
};
}  // namespace yahboom_path_controller

PLUGINLIB_EXPORT_CLASS(yahboom_path_controller::HeadingController, nav2_core::Controller)
