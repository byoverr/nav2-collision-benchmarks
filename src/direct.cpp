#include "experiment.hpp"
#include <algorithm>
#include <cmath>
#include <random>
#include <stdexcept>

namespace bench {
namespace {
using Decisions = std::vector<unsigned char>;

std::vector<Pose> samplePoses(const Scenario & scenario) {
  const double cosine = std::cos(scenario.heading);
  const double sine = std::sin(scenario.heading);
  std::mt19937 random(scenario.seed);
  auto noise = [&] { return 2. * random() / random.max() - 1.; };

  std::vector<Pose> poses;
  poses.reserve(scenario.batch_size);
  for (int i = 0; i < scenario.batch_size; ++i) {
    const double along = 1.1 * noise();
    const double across = .17 * noise();
    poses.push_back({along * cosine - across * sine, along * sine + across * cosine,
                     scenario.heading + .32 * noise()});
  }
  return poses;
}

void checkDecisions(const Decisions & expected, const Decisions & actual,
                    const std::string & method, int repeat) {
  const auto mismatch = std::mismatch(actual.begin(), actual.end(), expected.begin());
  if (mismatch.first != actual.end()) {
    const auto pose = mismatch.first - actual.begin();
    throw std::runtime_error(method + " differs from stock at repeat " + std::to_string(repeat) +
                             ", pose " + std::to_string(pose));
  }
}
} // namespace

void runDirect(const Scenario & scenario, std::ostream & out) {
  Map map(scenario.width, scenario.width, scenario.resolution, scenario.origin(), scenario.origin(),
          0);
  Field field(scenario.width, scenario.width);
  const auto poses = samplePoses(scenario);
  auto participants = configureCheckers(scenario.polygon, scenario.resolution);
  std::vector<Decisions> decisions(participants.size(), Decisions(poses.size()));

  for (int repeat = warmup; repeat < scenario.repeats; ++repeat) {
    fillMap(scenario, map, repeat);
    const double edt_us = timeMicros([&] { computeDistances(map, field); });
    for (size_t slot = 0; slot < participants.size(); ++slot) {
      const auto index = rotatedIndex(slot, repeat, participants.size());
      auto & [checker, timing] = participants[index];
      auto & results = decisions[index];
      timing.edt_us = edt_us;
      timing.prepare_us = timeMicros([&] { checker->prepare(map, field); });
      timing.work_us = timeMicros([&] {
        for (size_t i = 0; i < poses.size(); ++i) {
          results[i] = checker->collision(poses[i]);
        }
      });
    }

    // Stock may have run last. Compare only after all timers have stopped.
    for (size_t i = 0; i < participants.size(); ++i) {
      auto & [checker, timing] = participants[i];
      checkDecisions(decisions.front(), decisions[i], checker->name(), repeat);
      timing.calls = poses.size();
      timing.hits = std::count(decisions[i].begin(), decisions[i].end(), 1);
    }
    if (repeat != warmup) {
      writeResults(out, scenario, repeat, participants);
    }
  }
}
} // namespace bench
