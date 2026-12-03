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
public:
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
    if (std::hypot(end.position.x, end.position.y) <= goal_dist_tol_) {
      rotateToHeading(forward, turn, tf2::getYaw(end.orientation), velocity);
    } else if (std::abs(heading) >= rotate_to_heading_min_angle_) {
      rotateToHeading(forward, turn, heading, velocity);
    } else {
      const double curvature = distance > 1e-4 ? 2.0 * point.y / (distance * distance) : 0.0;
      // Regulate a speed magnitude before applying the chosen direction.
      double sign = 1.0;
      forward = desired_linear_vel_;
      applyConstraints(curvature, velocity, costAtPose(pose.pose.position.x, pose.pose.position.y),
        path, forward, sign);
      constexpr double half_pi = 1.5707963267948966;
      forward = std::min(forward, desired_linear_vel_ *
        std::cos(half_pi * heading / rotate_to_heading_min_angle_));
      // Keep correcting heading even when the cosine envelope approaches zero.
      forward *= travel.sign;
      const double steering = std::max(std::abs(forward * curvature),
        rotate_to_heading_angular_vel_ * std::abs(heading) / rotate_to_heading_min_angle_);
      turn = std::copysign(std::min(steering, rotate_to_heading_angular_vel_), heading);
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
