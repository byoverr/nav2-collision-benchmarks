#pragma once

#include "footprint_masks.hpp"
#include "packed_costmap.hpp"

namespace mppi {
// Conservative prefilter for Nav2's perimeter checker.
// Configure geometry once, refresh the map per batch, then query many poses.
class FootprintBitmask {
public:
  bool ready() const { return geometry_ready_; }

  void configure(const bitmask::Polygon & footprint, double resolution, int heading_bins,
                 int subcell_bins) {
    if (geometry_ready_ && footprint == footprint_ && resolution == resolution_ &&
        heading_bins == heading_bins_ && subcell_bins == subcell_bins_) {
      return;
    }
    map_ready_ = false;
    geometry_ready_ = masks_.build(footprint, resolution, heading_bins, subcell_bins);
    footprint_ = footprint;
    resolution_ = resolution;
    heading_bins_ = heading_bins;
    subcell_bins_ = subcell_bins;
  }

  void buildPlane(const nav2_costmap_2d::Costmap2D & map, bool tracking_unknown) {
    map_ready_ = false;
    if (geometry_ready_ && map.getResolution() == resolution_) {
      map_.refresh(map, tracking_unknown, masks_.radius, masks_.max_level);
      map_ready_ = true;
    }
  }

  // Only false certifies clearance. All other poses need the exact Nav2 check.
  bool mayCollide(double x, double y, double yaw) const {
    return !map_ready_ || map_.mayCollide(masks_, x, y, yaw);
  }

private:
  bitmask::Polygon footprint_;
  double resolution_{};
  int heading_bins_{}, subcell_bins_{};
  bool geometry_ready_{false};
  bool map_ready_{false};
  bitmask::FootprintMasks masks_;
  bitmask::PackedCostmap map_;
};
} // namespace mppi
