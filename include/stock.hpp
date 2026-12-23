#pragma once
#include "checker.hpp"

namespace bench {
class Stock : public Checker {
public:
  std::string name() const override { return "stock"; }
  void configure(const Shape & shape, double) override { shape_ = shape; }
  void prepare(Map & map, const Field &) override { checker_.setCostmap(&map); }
  bool collision(Pose p) override {
    const auto cost = checker_.footprintCostAtPose(p.x, p.y, p.yaw, shape_);
    return cost == nav2_costmap_2d::LETHAL_OBSTACLE || cost == nav2_costmap_2d::NO_INFORMATION;
  }

private:
  Shape shape_;
  nav2_costmap_2d::FootprintCollisionChecker<Map *> checker_;
};

} // namespace bench
