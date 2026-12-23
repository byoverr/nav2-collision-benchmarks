#pragma once

#include "footprint_masks.hpp"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"

#if defined(__ARM_NEON) && !defined(MPPI_BITMASK_SCALAR)
#include <arm_neon.h>
#endif

namespace mppi::bitmask {
// Level zero stores one bit per blocked cell. Higher levels combine adjacent rows.
class PackedCostmap {
public:
  void refresh(const nav2_costmap_2d::Costmap2D & map, bool track_unknown, int radius,
               int max_level) {
    width_ = map.getSizeInCellsX();
    height_ = map.getSizeInCellsY();
    origin_x_ = map.getOriginX();
    origin_y_ = map.getOriginY();
    resolution_ = map.getResolution();

    // Pad with blocked cells and leave one extra word for unaligned reads.
    padding_y_ = radius + 2;
    padding_x_ = wordsFor(padding_y_) * word_width;
    stride_ = wordsFor(width_ + 2 * padding_x_) + 1;
    levels_.resize(max_level + 1);
    auto & plane = levels_.front();
    plane.assign(size_t(height_ + 2 * padding_y_) * stride_, ~Word{0});

    for (int y = 0; y < height_; ++y) {
      const auto * costs = map.getCharMap() + size_t(y) * width_;
      Word * row = plane.data() + size_t(y + padding_y_) * stride_ + padding_x_ / word_width;
      int x = 0;
      for (; x + word_width <= width_; x += word_width) {
        row[x / word_width] = packWord(costs + x, track_unknown);
      }
      // The unused high bits of a partial word must remain blocked.
      for (int bit = 0; x + bit < width_; ++bit) {
        if (!blocked(costs[x + bit], track_unknown)) {
          row[x / word_width] &= ~(Word{1} << bit);
        }
      }
    }
    buildRowIndex();
  }

  bool mayCollide(const FootprintMasks & masks, double x, double y, double yaw) const {
    const double grid_x = (x - origin_x_) / resolution_;
    const double grid_y = (y - origin_y_) / resolution_;
    if (!fits(grid_x, width_, padding_x_, masks.radius) ||
        !fits(grid_y, height_, padding_y_, masks.radius)) {
      return true;
    }

    const int cell_x = static_cast<int>(std::floor(grid_x));
    const int cell_y = static_cast<int>(std::floor(grid_y));
    const auto * mask = masks.lookup(yaw, grid_x - cell_x, grid_y - cell_y);
    if (!mask) {
      return true;
    }

    const Cell anchor{cell_x + padding_x_, cell_y + padding_y_};
    return boxOccupied(*mask, anchor) && perimeterOccupied(*mask, anchor);
  }

private:
  static int wordsFor(int cells) { return (cells + word_width - 1) / word_width; }

  static bool fits(double coordinate, int size, int padding, int radius) {
    // Positive tests also reject NaN before any conversion to integer.
    return coordinate >= radius - padding && coordinate < size + padding - radius - 1;
  }

  static bool blocked(unsigned char cost, bool track_unknown) {
    return cost == nav2_costmap_2d::LETHAL_OBSTACLE ||
           (cost == nav2_costmap_2d::NO_INFORMATION && !track_unknown);
  }

  static Word packWord(const unsigned char * costs, bool track_unknown) {
#if defined(__ARM_NEON) && !defined(MPPI_BITMASK_SCALAR)
    // Assign each hit its bit within a byte, then sum groups of eight lanes.
    const auto lethal = vdupq_n_u8(nav2_costmap_2d::LETHAL_OBSTACLE);
    const auto unknown = vdupq_n_u8(nav2_costmap_2d::NO_INFORMATION);
    constexpr uint8_t weights[16] = {1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128};
    uint8x16_t groups[4];
    for (int i = 0; i < 4; ++i) {
      const auto cells = vld1q_u8(costs + 16 * i);
      auto hits = vceqq_u8(cells, lethal);
      if (!track_unknown) {
        hits = vorrq_u8(hits, vceqq_u8(cells, unknown));
      }
      groups[i] = vandq_u8(hits, vld1q_u8(weights));
    }
    const auto pairs = vpaddq_u8(groups[0], groups[1]);
    const auto other_pairs = vpaddq_u8(groups[2], groups[3]);
    const auto fours = vpaddq_u8(pairs, other_pairs);
    return vgetq_lane_u64(vreinterpretq_u64_u8(vpaddq_u8(fours, fours)), 0);
#else
    Word bits = 0;
    for (int bit = 0; bit < word_width; ++bit) {
      bits |= Word{blocked(costs[bit], track_unknown)} << bit;
    }
    return bits;
#endif
  }

  void buildRowIndex() {
    const size_t size = levels_.front().size();
    for (size_t level = 1; level < levels_.size(); ++level) {
      const auto & previous = levels_[level - 1];
      auto & current = levels_[level];
      current.resize(size);
      const size_t offset = stride_ << (level - 1);
      const size_t valid = size > offset ? size - offset : 0;
      for (size_t i = 0; i < valid; ++i) {
        current[i] = previous[i] | previous[i + offset];
      }
      std::fill(current.begin() + valid, current.end(), ~Word{0});
    }
  }

  // Extract 64 consecutive cells, possibly spanning two machine words.
  static Word window(const Word * row, int column) {
    const Word * words = row + column / word_width;
    const int shift = column % word_width;
    // Split the left shift to avoid shifting by 64 when aligned.
    return (words[0] >> shift) | ((words[1] << 1) << (word_width - 1 - shift));
  }

  bool boxOccupied(const Mask & mask, Cell anchor) const {
    const Word * level = levels_[mask.level].data();
    const Word * first = level + (anchor.y + mask.box.front().y) * stride_;
    const Word * second = level + (anchor.y + mask.second_row) * stride_;
    Word hits = 0;
    for (const auto & segment : mask.box) {
      const int column = anchor.x + segment.x;
      hits |= (window(first, column) | window(second, column)) & segment.bits;
    }
    return hits != 0;
  }

  bool perimeterOccupied(const Mask & mask, Cell anchor) const {
    Word hits = 0;
    for (const auto & segment : mask.perimeter) {
      const Word * row = levels_.front().data() + (anchor.y + segment.y) * stride_;
      hits |= window(row, anchor.x + segment.x) & segment.bits;
    }
    return hits != 0;
  }

  int width_{}, height_{};
  int padding_x_{}, padding_y_{};
  size_t stride_{};
  double origin_x_{}, origin_y_{}, resolution_{};
  std::vector<std::vector<Word>> levels_;
};
} // namespace mppi::bitmask
