#include "experiment.hpp"
#include <rclcpp/rclcpp.hpp>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

namespace bench {
// One line per case, expanded from matrix.json by tools/matrix.py.
Scenario readScenario(const std::string & line) {
  std::istringstream input(line);
  Scenario scenario;
  int vertices;
  input >> scenario.engine >> scenario.scene >> scenario.shape >> scenario.width >>
      scenario.batch_size >> scenario.repeats >> scenario.seed >> scenario.resolution >>
      scenario.heading >> scenario.gap >> scenario.area >> vertices;
  if (!input || vertices < 3 || vertices > 128 || scenario.width <= 0 || scenario.batch_size <= 0 ||
      scenario.resolution <= 0 || scenario.repeats <= 0) {
    throw std::runtime_error("Invalid scenario parameters");
  }
  scenario.polygon.resize(vertices);
  for (auto & point : scenario.polygon) {
    if (!(input >> point.x >> point.y)) {
      throw std::runtime_error("Missing polygon vertex");
    }
  }
  if (!(input >> std::ws).eof()) {
    throw std::runtime_error("Extra scenario fields");
  }
  return scenario;
}

void writeResults(std::ostream & out, const Scenario & scenario, int repeat,
                  const Participants & methods) {
  for (const auto & [checker, timing] : methods) {
    out << scenario.engine << ',' << scenario.scene << ',' << scenario.shape << ',' << scenario.area
        << ',' << scenario.width << ',' << scenario.resolution << ',' << scenario.batch_size << ','
        << scenario.seed << ',' << repeat << ',' << checker->name() << ',' << timing.setup_us << ','
        << timing.edt_us << ',' << timing.prepare_us << ',' << timing.work_us << ',' << timing.calls
        << ',' << timing.hits << '\n';
  }
}

void runSuite(const char * input_path, const char * output_path) {
  std::ifstream input(input_path);
  if (!input) {
    throw std::runtime_error("Cannot open scenario list");
  }
  std::ofstream output(output_path);
  output.exceptions(std::ios::failbit | std::ios::badbit);
  output << "engine,scene,shape,area_m2,width,resolution,batch,seed,repeat,method,"
            "setup_us,edt_us,prepare_us,query_us,calls,hits\n";

  int line_number = 0;
  std::string line;
  while (std::getline(input, line)) {
    ++line_number;
    try {
      const auto scenario = readScenario(line);
      if (scenario.engine == "direct") {
        runDirect(scenario, output);
      } else if (scenario.engine == "critic") {
        runCritic(scenario, output);
      } else {
        throw std::runtime_error("Unknown engine: " + scenario.engine);
      }
    } catch (const std::exception & error) {
      throw std::runtime_error("Case " + std::to_string(line_number) + ": " + error.what());
    }
  }
  if (!line_number || input.bad()) {
    throw std::runtime_error("Empty or unreadable scenario list");
  }
  output.close();
}
} // namespace bench

int main(int argc, char ** argv) {
  if (argc != 3) {
    std::cerr << "Usage: collision_bench cases.txt raw.csv\n";
    return 2;
  }
  rclcpp::init(0, nullptr);
  int status = 0;
  try {
    bench::runSuite(argv[1], argv[2]);
  } catch (const std::exception & error) {
    std::cerr << error.what() << '\n';
    status = 1;
  }
  rclcpp::shutdown();
  return status;
}
