#include <stdexcept>

#include "bitmask/footprint_bitmask.hpp"
#include "stock.hpp"

namespace bench {
class Bitmask final : public Stock {
public:
  std::string name() const override { return "bitmask"; }

  void configure(const Shape & shape, double resolution) override {
    constexpr int heading_bins = 128;
    constexpr int subcell_bins = 2;
    Stock::configure(shape, resolution);
    mask_.configure(shape, resolution, heading_bins, subcell_bins);
    if (!mask_.ready()) {
      throw std::runtime_error("unsupported footprint");
    }
  }

  void prepare(Map & map, const Field & field) override {
    Stock::prepare(map, field);
    constexpr bool track_unknown = false;
    mask_.buildPlane(map, track_unknown);
  }

  bool collision(Pose pose) override {
    if (!mask_.mayCollide(pose.x, pose.y, pose.yaw)) {
      return false;
    }
    return Stock::collision(pose);
  }

private:
  mppi::FootprintBitmask mask_;
};

std::unique_ptr<Checker> make_bitmask() { return std::make_unique<Bitmask>(); }
} // namespace bench
