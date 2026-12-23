"""Generate a local CostCritic variant. Never edit the upstream checkout."""

import sys
from pathlib import Path

root = Path(sys.argv[1]) / "nav2_mppi_controller"
out = Path(sys.argv[2])
inc = "nav2_mppi_controller/critics/cost_critic.hpp"
header = (root / "include" / inc).read_text()
source = (root / "src/critics/cost_critic.cpp").read_text()


def replace(text, old, new):
    if text.count(old) != 1:
        raise RuntimeError(f"Nav2 changed, review adapter at {old!r}")
    return text.replace(old, new)


header = replace(
    header,
    "class CostCritic : public CriticFunction\n{",
    """class CostCritic : public CriticFunction
{
public:
  bench::Checker * method{};
  size_t calls{};""",
)
header = replace(
    header,
    """      score_cost = static_cast<float>(collision_checker_.footprintCostAtPose(
          static_cast<double>(x), static_cast<double>(y), static_cast<double>(theta),
          footprint));""",
    """      (void)footprint;
      ++calls;
      return method->collision({x,y,theta});""",
)
header = header.replace("COST_CRITIC_HPP_", "BENCH_CRITIC_HPP_")
source = replace(source, '#include "' + inc + '"', '#include "adapted.hpp"')
source = source.split("#include <pluginlib/class_list_macros.hpp>")[0]
(out / "adapted.hpp").write_text(
    '#include "checker.hpp"\n' + header.replace("CostCritic", "BenchCritic")
)
(out / "adapted.cpp").write_text(source.replace("CostCritic", "BenchCritic"))
