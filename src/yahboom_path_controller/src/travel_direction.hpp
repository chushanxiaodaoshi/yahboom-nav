#pragma once

#include <cmath>

namespace yahboom_path_controller
{
struct TravelDirection
{
  double sign;
  double heading_error;
};

// The rear axis is the nearest axis exactly when the point is behind the axle.
inline TravelDirection selectTravelDirection(double x, double y, bool allow_reversing)
{
  const double sign = allow_reversing && x < 0.0 ? -1.0 : 1.0;
  // 倒车时将前视向量旋转半周，直接算出车尾对准前视点还需要转过的角度。
  return {sign, std::atan2(sign * y, sign * x)};
}
}  // namespace yahboom_path_controller
