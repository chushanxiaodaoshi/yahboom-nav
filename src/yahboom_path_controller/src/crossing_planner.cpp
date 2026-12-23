#include <algorithm>
#include <cmath>
#include <mutex>
#include "geometry_msgs/msg/polygon_stamped.hpp"
#include "nav2_navfn_planner/navfn_planner.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2/utils.h"

namespace yahboom_path_controller
{
using Tracks = geometry_msgs::msg::PolygonStamped;
using Grid = nav2_costmap_2d::Costmap2D;
using Pose = geometry_msgs::msg::PoseStamped;

class CrossingPlanner : public nav2_navfn_planner::NavfnPlanner
{
  std::mutex mutex_;
  Tracks::ConstSharedPtr tracks_;
  rclcpp::Subscription<Tracks>::SharedPtr sub_;

  static double length(const nav_msgs::msg::Path & path)
  {
    double result = 0;
    for (size_t i = 1; i < path.poses.size(); ++i) {
      const auto & a = path.poses[i - 1].pose.position;
      const auto & b = path.poses[i].pose.position;
      result += std::hypot(b.x - a.x, b.y - a.y);
    }
    return result;
  }

  static bool smallDetour(const nav_msgs::msg::Path & original,
    const nav_msgs::msg::Path & candidate)
  {
    if (candidate.poses.empty() || length(candidate) > length(original) + 0.15) {
      return false;
    }
    for (const auto & pose : candidate.poses) {
      const auto & p = pose.pose.position;
      if (std::none_of(original.poses.begin(), original.poses.end(), [&](const auto & ref) {
          return std::hypot(p.x - ref.pose.position.x, p.y - ref.pose.position.y) <= 0.25;
        })) {
        return false;
      }
    }
    return true;
  }

  // Each pair contains the observed centre (z = radius) and its 1 s forecast.
  bool addCosts(Grid & grid, const nav_msgs::msg::Path & path, const Tracks & msg,
    const geometry_msgs::msg::Transform & transform, double age)
  {
    const double angle = tf2::getYaw(transform.rotation);
    const double c = std::cos(angle), s = std::sin(angle);
    const auto & points = msg.polygon.points;
    bool changed = false;
    for (size_t k = 0; k + 1 < points.size(); k += 2) {
      const auto & p = points[k];
      const double dx = points[k + 1].x - p.x, dy = points[k + 1].y - p.y;
      const double vx = c * dx - s * dy, vy = s * dx + c * dy;
      const double speed = std::hypot(vx, vy);
      if (!(speed >= 0.12 && speed <= 2.01 && p.z >= 0 && p.z <= 0.41)) {
        continue;
      }
      const double x = transform.translation.x + c * p.x - s * p.y + age * vx;
      const double y = transform.translation.y + s * p.x + c * p.y + age * vy;
      double distance = 0.0;
      double best = 0.18 + p.z;
      double cx = 0, cy = 0;
      bool conflict = false;
      for (size_t i = 1; i < path.poses.size(); ++i) {
        const auto & a = path.poses[i - 1].pose.position;
        const auto & b = path.poses[i].pose.position;
        const double step = std::hypot(b.x - a.x, b.y - a.y);
        distance += step;
        // Nominal cruise speed from FollowPath. Re-evaluate on every 0.5 s plan.
        const double t = distance / 0.15;
        if (t > 3.5) {break;}
        if (step < 1e-6 || distance < 0.12) {continue;}
        const double lateral = ((b.x - a.x) * vy - (b.y - a.y) * vx) / step;
        if (std::abs(lateral) < 0.65 * speed) {continue;}
        // Closest simultaneous approach within this segment. A fast target
        // may cross between two grid samples even if both endpoints are clear.
        const double dt = step / 0.15;
        const double rx = b.x - x - t * vx, ry = b.y - y - t * vy;
        const double ux = (b.x - a.x) / dt - vx, uy = (b.y - a.y) / dt - vy;
        const double back = std::clamp((rx * ux + ry * uy) /
          std::max(1e-9, ux * ux + uy * uy), 0.0, dt);
        const double separation = std::hypot(rx - back * ux, ry - back * uy);
        if (separation < best) {
          best = separation;
          // Offset the penalty towards the leading side of the crossing.
          cx = b.x + 0.10 * vx / speed;
          cy = b.y + 0.10 * vy / speed;
          conflict = true;
        }
      }
      if (!conflict) {continue;}
      const double radius = std::min(speed > 0.5 ? 0.19 : 0.29, 0.16 + p.z);
      int x0, y0, x1, y1;
      grid.worldToMapEnforceBounds(cx - radius, cy - radius, x0, y0);
      grid.worldToMapEnforceBounds(cx + radius, cy + radius, x1, y1);
      for (int j = y0; j <= y1; ++j) {
        for (int i = x0; i <= x1; ++i) {
          double wx, wy;
          grid.mapToWorld(i, j, wx, wy);
          const double weight = 1.0 - std::hypot(wx - cx, wy - cy) / radius;
          if (weight <= 0) {continue;}
          const auto cost = static_cast<unsigned char>(150 * weight);
          if (cost > grid.getCost(i, j)) {
            grid.setCost(i, j, cost);
            changed = true;
          }
        }
      }
    }
    return changed;
  }

public:
  void configure(const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent,
    std::string name, std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map) override
  {
    NavfnPlanner::configure(parent, name, tf, map);
    sub_ = parent.lock()->create_subscription<Tracks>("/crossing_tracks", 1,
      [this](Tracks::ConstSharedPtr msg) {
        std::lock_guard<std::mutex> lock(mutex_);
        tracks_ = msg;
      });
  }

  nav_msgs::msg::Path createPlan(const Pose & start, const Pose & goal) override
  {
    const auto original = NavfnPlanner::createPlan(start, goal);
    Tracks::ConstSharedPtr tracks;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      tracks = tracks_;
    }
    if (!tracks || tracks->polygon.points.empty() || original.poses.empty()) {
      return original;
    }
    const double age = (clock_->now() - rclcpp::Time(tracks->header.stamp)).seconds();
    if (age < 0 || age > 0.45) {return original;}
    geometry_msgs::msg::Transform transform;
    try {
      transform = tf_->lookupTransform(global_frame_, tracks->header.frame_id,
        tf2::TimePointZero).transform;
    } catch (const tf2::TransformException &) {
      return original;
    }
    Grid snapshot;
    {
      std::lock_guard<Grid::mutex_t> lock(*costmap_->getMutex());
      snapshot = *costmap_;
    }
    if (!addCosts(snapshot, original, *tracks, transform, age)) {return original;}
    // NavFn reads costmap_ during createPlan. Restore it on every return and exception.
    struct Restore {
      Grid * & target;
      Grid * saved;
      ~Restore() {target = saved;}
    } restore{costmap_, costmap_};
    costmap_ = &snapshot;
    auto candidate = NavfnPlanner::createPlan(start, goal);
    if (!smallDetour(original, candidate)) {
      RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000, "Prediction detour too large: yielding on original route");
      return original;
    }
    RCLCPP_INFO_THROTTLE(logger_, *clock_, 1000, "Crossing conflict: planned with predicted costs");
    return candidate;
  }
};
}  // namespace yahboom_path_controller

PLUGINLIB_EXPORT_CLASS(yahboom_path_controller::CrossingPlanner, nav2_core::GlobalPlanner)
