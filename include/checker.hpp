#pragma once

#include <memory>
#include <string>
#include <vector>
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/distance_transform.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"

namespace bench {
using Map = nav2_costmap_2d::Costmap2D;
using Shape = std::vector<geometry_msgs::msg::Point>;
using Field = nav2_costmap_2d::MatrixXfRM;
struct Pose {
  double x, y, yaw;
};

// Inputs outlive the checker. The map and field are read-only during a batch.
// Nav2's checker requires a non-const map pointer.
struct Checker {
  virtual ~Checker() = default;
  virtual std::string name() const = 0;
  virtual void configure(const Shape & shape, double resolution) = 0;
  virtual void prepare(Map & map, const Field & distance_cells) = 0;
  virtual bool collision(Pose p) = 0;
};

using Methods = std::vector<std::unique_ptr<Checker>>;
Methods methods();
} // namespace bench
