#include "experiment.hpp"
#include "adapted.hpp"
#include "nav2_mppi_controller/critics/cost_critic.hpp"
#include <random>
#include <sstream>

namespace bench {
namespace {
using CostmapROS = nav2_costmap_2d::Costmap2DROS;
constexpr int time_steps = 56;
constexpr float step_seconds = .05f;

std::shared_ptr<CostmapROS> createCostmap(const Scenario & scenario) {
  std::ostringstream footprint;
  footprint << "[";
  for (auto & point : scenario.polygon) {
    if (&point != &scenario.polygon.front()) {
      footprint << ",";
    }
    footprint << "[" << point.x << "," << point.y << "]";
  }
  footprint << "]";
  rclcpp::NodeOptions options;
  options.parameter_overrides({{"width", 4},
                               {"height", 4},
                               {"resolution", scenario.resolution},
                               {"footprint", footprint.str()},
                               {"footprint_padding", 0.0},
                               {"plugins", std::vector<std::string>{"inflation_layer"}},
                               {"inflation_layer.plugin", "nav2_costmap_2d::InflationLayer"},
                               {"inflation_layer.inflation_radius", 1.0},
                               {"inflation_layer.cost_scaling_factor", 3.0}});
  auto ros = std::make_shared<nav2_costmap_2d::Costmap2DROS>(options);
  if (ros->on_configure(rclcpp_lifecycle::State{}) !=
      rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn::SUCCESS) {
    throw std::runtime_error("Costmap2DROS configuration failed");
  }
  const double origin = scenario.origin();
  ros->getLayeredCostmap()->resizeMap(scenario.width, scenario.width, scenario.resolution, origin,
                                      origin);
  ros->setRobotFootprint(scenario.polygon);
  fillMap(scenario, *ros->getCostmap(), 0);
  return ros;
}

void inflateMap(std::shared_ptr<CostmapROS> & ros, int width) {
  auto inflation = std::dynamic_pointer_cast<nav2_costmap_2d::InflationLayer>(
      nav2_costmap_2d::InflationLayerInterface::getInflationLayer(ros, "inflation_layer"));
  if (!inflation) {
    throw std::runtime_error("missing inflation layer");
  }
  inflation->updateCosts(*ros->getCostmap(), 0, 0, width, width);
}

std::shared_ptr<nav2::LifecycleNode> createControllerNode() {
  rclcpp::NodeOptions params;
  params.parameter_overrides({{"CostCritic.consider_footprint", true},
                              {"CostCritic.trajectory_point_step", 2},
                              {"CostCritic.num_threads", 1},
                              {"CostCritic.inflation_layer_name", "inflation_layer"}});
  return std::make_shared<nav2::LifecycleNode>("benchmark", params);
}

void generateTrajectories(const Scenario & scenario, mppi::models::Trajectories & trajectories) {
  trajectories.reset(scenario.batch_size, time_steps);
  constexpr float dt = step_seconds;
  std::mt19937 rng(scenario.seed);
  auto noise = [&] { return 2. * rng() / rng.max() - 1.; };
  for (int i = 0; i < scenario.batch_size; ++i) {
    double x = -.75 * cos(scenario.heading), y = -.75 * sin(scenario.heading),
           yaw = scenario.heading;
    const double turn = .2 * noise();
    for (int j = 0; j < time_steps; ++j) {
      yaw += dt * (turn + .55 * noise());
      const double distance = dt * (.48 + .12 * noise());
      x += distance * cos(yaw);
      y += distance * sin(yaw);
      trajectories.x(i, j) = x;
      trajectories.y(i, j) = y;
      trajectories.yaws(i, j) = yaw;
    }
  }
}

// CriticData stores references. Keep its inputs and outputs alive across all methods.
struct Batch {
  mppi::models::State state;
  mppi::models::Trajectories trajectories;
  mppi::models::Path path;
  geometry_msgs::msg::Pose goal;
  Eigen::ArrayXf costs;
  float dt = step_seconds;
  mppi::CriticData data{state, trajectories, path,    goal,         costs,        dt,
                        false, nullptr,      nullptr, std::nullopt, std::nullopt, {}};

  explicit Batch(const Scenario & scenario) {
    state.local_path_length = 10.f;
    generateTrajectories(scenario, trajectories);
    costs.resize(scenario.batch_size);
    reset();
  }

  void reset() {
    costs.setZero();
    data.trajectories_in_collision.assign(costs.size(), false);
    data.fail_flag = false;
  }
};

struct Reference {
  Eigen::ArrayXf costs;
  std::vector<bool> collisions;
  bool failed;

  void verify(const Batch & batch, const std::string & method) const {
    if (!(costs == batch.costs).all() || collisions != batch.data.trajectories_in_collision ||
        failed != batch.data.fail_flag) {
      throw std::runtime_error("CostCritic mismatch for " + method);
    }
  }
};

// Stock timings must exclude the adapter's per-pose counter.
size_t countStockCalls(mppi::critics::BenchCritic & adapter, Checker & stock, Map & map,
                       const Field & field, Batch & batch, const Reference & expected) {
  adapter.method = &stock;
  adapter.calls = 0;
  stock.prepare(map, field);
  batch.reset();
  adapter.score(batch.data);
  expected.verify(batch, "stock adapter");
  return adapter.calls;
}
} // namespace

void runCritic(const Scenario & scenario, std::ostream & out) {
  auto ros = createCostmap(scenario);
  auto & map = *ros->getCostmap();
  Field field(scenario.width, scenario.width);
  const double edt_us = timeMicros([&] { computeDistances(map, field); });
  inflateMap(ros, scenario.width);

  auto node = createControllerNode();
  std::string controller = "mppi";
  mppi::ParametersHandler parameters(node, controller);
  mppi::critics::CostCritic original;
  mppi::critics::BenchCritic adapter;
  original.on_configure(node, controller, "CostCritic", ros, &parameters);
  adapter.on_configure(node, controller, "CostCritic", ros, &parameters);

  Batch batch(scenario);
  original.score(batch.data);
  const Reference expected{batch.costs, batch.data.trajectories_in_collision, batch.data.fail_flag};
  const int hits = std::count(expected.collisions.begin(), expected.collisions.end(), true);

  const auto footprint = ros->getRobotFootprint();
  auto participants = configureCheckers(footprint, scenario.resolution);
  const auto stock_calls =
      countStockCalls(adapter, *participants.front().checker, map, field, batch, expected);

  for (int repeat = warmup; repeat < scenario.repeats; ++repeat) {
    for (size_t slot = 0; slot < participants.size(); ++slot) {
      const auto index = rotatedIndex(slot, repeat, participants.size());
      auto & [checker, timing] = participants[index];
      batch.reset();
      timing.edt_us = edt_us;
      timing.hits = hits;
      if (index == 0) {
        timing.work_us = timeMicros([&] { original.score(batch.data); });
        timing.calls = stock_calls;
      } else {
        adapter.method = checker.get();
        adapter.calls = 0;
        timing.prepare_us = timeMicros([&] { checker->prepare(map, field); });
        timing.work_us = timeMicros([&] { adapter.score(batch.data); });
        timing.calls = adapter.calls;
      }
      expected.verify(batch, checker->name());
    }
    if (repeat != warmup) {
      writeResults(out, scenario, repeat, participants);
    }
  }
  node->shutdown();
  ros->shutdown();
}
} // namespace bench
