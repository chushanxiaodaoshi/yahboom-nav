#pragma once
#include <algorithm>
#include <cmath>

namespace yahboom_path_controller
{
template<class Path>
double length(const Path & path)
{
  double result = 0;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const auto & a = path.poses[i - 1].pose.position;
    const auto & b = path.poses[i].pose.position;
    result += std::hypot(b.x - a.x, b.y - a.y);
  }
  return result;
}

template<class Path>
bool smallDetour(const Path & original,
  const Path & candidate)
{
  // 只限制预测避障额外增加的路程，常规路线为绕开固定障碍物走过的弯路也计入基准。
  if (candidate.poses.empty() || length(candidate) > length(original) + 0.06) {
    return false;
  }
  // 两条路线可能长度相近但走向不同，因此还要求每个候选点距某个原路径采样点不超过 10 cm。
  for (const auto & pose : candidate.poses) {
    const auto & p = pose.pose.position;
    if (std::none_of(original.poses.begin(), original.poses.end(), [&](const auto & ref) {
        return std::hypot(p.x - ref.pose.position.x, p.y - ref.pose.position.y) <= 0.10;
      })) {
      return false;
    }
  }
  return true;
}
}  // namespace yahboom_path_controller
