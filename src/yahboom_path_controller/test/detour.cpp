#include "../src/detour.hpp"
#include <cassert>
#include <vector>

struct Sample {
  struct { struct { double x, y; } position; } pose;
};
struct Route { std::vector<Sample> poses; };

int main()
{
  using yahboom_path_controller::smallDetour;
  Route straight;
  for (int i = 0; i <= 20; ++i) {
    straight.poses.push_back({{{i * 0.05, 0.0}}});
  }
  for (double offset : {-0.20, -0.08, 0.08, 0.13, 0.20}) {
    auto candidate = straight;
    for (auto & sample : candidate.poses) {
      auto & p = sample.pose.position;
      p.y = offset * (1 - std::abs(2 * p.x - 1));
    }
    assert(smallDetour(straight, candidate) == (std::abs(offset) <= 0.10));
  }
  auto zigzag = straight;
  zigzag.poses[10].pose.position.y = 0.09;
  assert(!smallDetour(straight, zigzag));
}
