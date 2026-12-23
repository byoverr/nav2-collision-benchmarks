// Copy to checkers/identity.cpp to test discovery and the exact fallback.
#include "stock.hpp"

namespace bench {
class Identity : public Stock {
public:
  std::string name() const override { return "identity"; }

  void configure(const Shape & polygon, double resolution) override {
    Stock::configure(polygon, resolution);
    // Build shape-specific data here.
  }

  void prepare(Map & map, const Field & distance_cells) override {
    Stock::prepare(map, distance_cells);
    // Build a map index here or retain a read-only view until the next prepare().
  }

  bool collision(Pose pose) override {
    // Use your own fast path here. Resolve uncertain poses exactly.
    return Stock::collision(pose);
  }
};

std::unique_ptr<Checker> make_identity() { return std::make_unique<Identity>(); }
} // namespace bench
