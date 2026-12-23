#pragma once

#include <algorithm>
#include <bit>
#include <cmath>
#include <cstdint>
#include <numbers>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_util/line_iterator.hpp"

namespace mppi::bitmask {
using Polygon = std::vector<geometry_msgs::msg::Point>;
using Word = std::uint64_t;
constexpr int word_width = 64;

struct Segment {
  int x, y; // Cell offsets from the robot's centre cell.
  Word bits;
};

// A conservative union of all perimeter rasters for one orientation and subcell bin.
struct Mask {
  std::vector<Segment> perimeter;
  std::vector<Segment> box;
  int level{}; // Each box segment covers 2^level rows.
  int second_row{};
};

struct Cell {
  int x, y;
};

struct Bounds {
  int left, right, bottom, top;

  template <class Visit> void forEachCell(Visit visit) const {
    for (int x = left; x <= right; ++x) {
      for (int y = bottom; y <= top; ++y) {
        visit(Cell{x, y});
      }
    }
  }
};

// Angles are in radians. Vertex coordinates and offsets are in grid cells.
struct Arc {
  double min_x, max_x, min_y, max_y;

  static Arc sweep(double x, double y, double start, double end) {
    const double radius = std::hypot(x, y);
    const double phase = std::atan2(y, x);
    start += phase;
    end += phase;
    const double first_x = radius * std::cos(start);
    const double first_y = radius * std::sin(start);
    Arc bounds{first_x, first_x, first_y, first_y};

    auto include = [&](double angle) {
      const double px = radius * std::cos(angle);
      const double py = radius * std::sin(angle);
      bounds.min_x = std::min(bounds.min_x, px);
      bounds.max_x = std::max(bounds.max_x, px);
      bounds.min_y = std::min(bounds.min_y, py);
      bounds.max_y = std::max(bounds.max_y, py);
    };

    // Between the endpoints, extrema can only occur at multiples of pi/2.
    include(end);
    constexpr double quarter_turn = std::numbers::pi / 2;
    const int first = static_cast<int>(std::ceil(start / quarter_turn));
    const int last = static_cast<int>(std::floor(end / quarter_turn));
    for (int axis = first; axis <= last; ++axis) {
      include(axis * quarter_turn);
    }
    return bounds;
  }

  Bounds cells(int sub_x, int sub_y, int subdivisions) const {
    // Expand both the subcell interval and the rotated coordinates at grid ties.
    constexpr double epsilon = 1e-6;
    auto lower = [&](int sub, double value) {
      const double offset = double(sub) / subdivisions - epsilon;
      return static_cast<int>(std::floor(offset + value - epsilon));
    };
    auto upper = [&](int sub, double value) {
      const double offset = double(sub + 1) / subdivisions + epsilon;
      return static_cast<int>(std::floor(offset + value + epsilon));
    };
    return {lower(sub_x, min_x), upper(sub_x, max_x), lower(sub_y, min_y), upper(sub_y, max_y)};
  }
};

// Temporary square centred at (0,0). Only the packed segments survive configuration.
class Raster {
public:
  explicit Raster(int radius)
      : radius_(radius), width_(2 * radius + 1), cells_(size_t(width_) * width_) {}

  Mask build(const std::vector<Bounds> & vertices) {
    std::fill(cells_.begin(), cells_.end(), 0);
    bounds_ = {radius_, -radius_, radius_, -radius_};
    for (size_t i = 1; i < vertices.size(); ++i) {
      addEdge(vertices[i - 1], vertices[i]);
    }
    // Direction matters at Bresenham ties. Nav2 closes from first to last.
    addEdge(vertices.front(), vertices.back());
    return pack();
  }

private:
  size_t index(int x, int y) const { return size_t(y + radius_) * width_ + (x + radius_); }

  void addEdge(const Bounds & from, const Bounds & to) {
    from.forEachCell([&](Cell start) {
      to.forEachCell([&](Cell end) {
        nav2_util::LineIterator line(start.x, start.y, end.x, end.y);
        for (; line.isValid(); line.advance()) {
          const int x = line.getX();
          const int y = line.getY();
          cells_[index(x, y)] = 1;
          bounds_.left = std::min(bounds_.left, x);
          bounds_.right = std::max(bounds_.right, x);
          bounds_.bottom = std::min(bounds_.bottom, y);
          bounds_.top = std::max(bounds_.top, y);
        }
      });
    });
  }

  Mask pack() const {
    Mask mask;
    for (int y = bounds_.bottom; y <= bounds_.top; ++y) {
      int x = bounds_.left;
      while (x <= bounds_.right && !cells_[index(x, y)]) {
        ++x;
      }
      for (; x <= bounds_.right; x += word_width) {
        Word bits = 0;
        const int length = std::min(word_width, bounds_.right - x + 1);
        for (int bit = 0; bit < length; ++bit) {
          bits |= Word{cells_[index(x + bit, y)]} << bit;
        }
        if (bits) {
          mask.perimeter.push_back({x, y, bits});
        }
      }
    }

    // Two overlapping power-of-two intervals cover every row of the box.
    const unsigned height = bounds_.top - bounds_.bottom + 1;
    mask.level = std::bit_width(height) - 1;
    mask.second_row = bounds_.top - (1 << mask.level) + 1;
    for (int x = bounds_.left; x <= bounds_.right; x += word_width) {
      const int length = std::min(word_width, bounds_.right - x + 1);
      mask.box.push_back({x, bounds_.bottom, ~Word{0} >> (word_width - length)});
    }
    return mask;
  }

  int radius_, width_;
  std::vector<std::uint8_t> cells_;
  Bounds bounds_{};
};

class FootprintMasks {
public:
  bool build(const Polygon & polygon, double resolution, int headings, int subdivisions) {
    if (polygon.size() < 3 || headings < 1 || subdivisions < 1 || !std::isfinite(resolution) ||
        resolution <= 0) {
      return false;
    }
    double max_radius = 0;
    for (const auto & point : polygon) {
      const double distance = std::hypot(point.x / resolution, point.y / resolution);
      if (!std::isfinite(distance) || distance > (INT32_MAX - 9) / 2) {
        return false;
      }
      max_radius = std::max(max_radius, distance);
    }

    radius = static_cast<int>(std::ceil(max_radius)) + 4;
    Raster raster(radius);
    std::vector<Arc> arcs(polygon.size());
    std::vector<Bounds> vertices(polygon.size());
    constexpr double turn = 2 * std::numbers::pi;
    constexpr double angle_margin = 1e-6;
    const double step = turn / headings;
    bins_per_radian_ = headings / turn;
    headings_ = headings;
    subdivisions_ = subdivisions;
    masks_.clear();
    max_level = 0;

    for (int heading = 0; heading < headings; ++heading) {
      for (size_t i = 0; i < polygon.size(); ++i) {
        arcs[i] = Arc::sweep(polygon[i].x / resolution, polygon[i].y / resolution,
                             heading * step - angle_margin, (heading + 1) * step + angle_margin);
      }
      for (int x = 0; x < subdivisions; ++x) {
        for (int y = 0; y < subdivisions; ++y) {
          for (size_t i = 0; i < arcs.size(); ++i) {
            vertices[i] = arcs[i].cells(x, y, subdivisions);
            const auto & v = vertices[i];
            if (v.left <= -radius || v.right >= radius || v.bottom <= -radius || v.top >= radius) {
              return false;
            }
          }
          masks_.push_back(raster.build(vertices));
          max_level = std::max(max_level, masks_.back().level);
        }
      }
    }
    return true;
  }

  const Mask * lookup(double yaw, double fraction_x, double fraction_y) const {
    const double bin = std::floor(yaw * bins_per_radian_);
    if (!(bin >= INT32_MIN && bin <= INT32_MAX)) {
      return nullptr;
    }
    int heading = static_cast<int>(bin) % headings_;
    if (heading < 0) {
      heading += headings_;
    }
    auto subcell = [&](double fraction) {
      return std::min(subdivisions_ - 1, static_cast<int>(fraction * subdivisions_));
    };
    const size_t column = size_t(heading) * subdivisions_ + subcell(fraction_x);
    return &masks_[column * subdivisions_ + subcell(fraction_y)];
  }

  int radius{};
  int max_level{};

private:
  int headings_{}, subdivisions_{};
  double bins_per_radian_{};
  std::vector<Mask> masks_;
};
} // namespace mppi::bitmask
