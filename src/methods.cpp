#include "experiment.hpp"
#include "stock.hpp"
#include <regex>
#include <set>
#include <stdexcept>

namespace bench {
// CMake generates the factory list from checkers/*.cpp.
#include "registry.inc"

Participants configureCheckers(const Shape & footprint, double resolution) {
  Participants participants;
  std::set<std::string> names;
  const std::regex valid_name("[a-z][a-z0-9_]*");
  for (auto & checker : methods()) {
    if (!checker) {
      throw std::runtime_error("Checker factory returned null");
    }
    const auto name = checker->name();
    if (!std::regex_match(name, valid_name) || !names.insert(name).second) {
      throw std::runtime_error("Invalid or duplicate checker name: " + name);
    }
    Measurement timing;
    timing.setup_us = timeMicros([&] { checker->configure(footprint, resolution); });
    participants.push_back({std::move(checker), timing});
  }
  return participants;
}
} // namespace bench
