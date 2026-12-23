#pragma once
#include "checker.hpp"
#include <chrono>
#include <ostream>

namespace bench {
struct Scenario {
  std::string engine, scene, shape;
  int width, batch_size, repeats, seed;
  double resolution, heading, gap, area;
  Shape polygon;

  double origin() const { return -0.5 * width * resolution; }
};

struct Measurement {
  double setup_us{}, edt_us{}, prepare_us{}, work_us{};
  size_t calls{};
  int hits{};
};

template <class Task> double timeMicros(Task task) {
  using namespace std::chrono;
  const auto start = steady_clock::now();
  task();
  return duration<double, std::micro>(steady_clock::now() - start).count();
}

// Stock must stay first for validation. Rotate only the execution order.
struct Participant {
  std::unique_ptr<Checker> checker;
  Measurement timing;
};
using Participants = std::vector<Participant>;
Participants configureCheckers(const Shape & footprint, double resolution);

constexpr int warmup = -1;
inline size_t rotatedIndex(size_t slot, int repeat, size_t count) {
  return (slot + repeat + 1) % count;
}

void fillMap(const Scenario & scenario, Map & map, int repeat);
void computeDistances(Map & map, Field & field);
void writeResults(std::ostream & out, const Scenario & scenario, int repeat,
                  const Participants & methods);
void runDirect(const Scenario & scenario, std::ostream & out);
void runCritic(const Scenario & scenario, std::ostream & out);
} // namespace bench
