#include "experiment.hpp"
#include <cmath>

namespace bench {
namespace {
bool isObstacle(const Scenario & scenario, double x, double y, double lateral) {
  if (scenario.scene == "wall") {
    return y >= .25 && y < .35;
  }
  if (scenario.scene == "corner") {
    return (y >= .28 && y < .38) || (x >= .62 && x < .72);
  }
  if (scenario.scene == "posts") {
    return lateral >= .24 && lateral < .38 && std::abs(std::remainder(x, .70)) < .08;
  }

  // A zero gap denotes open space. Other scenes use two 10 cm walls.
  const double half_gap = scenario.gap / 2;
  return scenario.gap > 0 && lateral >= half_gap && lateral < half_gap + .10;
}
} // namespace

void fillMap(const Scenario & scenario, Map & map, int repeat) {
  const double cosine = std::cos(scenario.heading);
  const double sine = std::sin(scenario.heading);
  const double shift = (repeat % 2) * scenario.resolution;
  for (int row = 0; row < scenario.width; ++row) {
    for (int col = 0; col < scenario.width; ++col) {
      const double x = (col + .5 - scenario.width * .5) * scenario.resolution;
      const double y = (row + .5 - scenario.width * .5) * scenario.resolution;
      const double lateral = std::abs(y * cosine - x * sine - shift);
      map.setCost(col, row,
                  isObstacle(scenario, x, y, lateral) ? nav2_costmap_2d::LETHAL_OBSTACLE
                                                      : nav2_costmap_2d::FREE_SPACE);
    }
  }
}

void computeDistances(Map & map, Field & field) {
  using Transform = nav2_costmap_2d::DistanceTransform;
  for (int i = 0; i < field.size(); ++i) {
    const bool lethal = map.getCharMap()[i] == nav2_costmap_2d::LETHAL_OBSTACLE;
    field.data()[i] = lethal ? 0.f : Transform::DT_INF;
  }
  Transform::distanceTransform2D(field, field.rows(), field.cols());
}
} // namespace bench
