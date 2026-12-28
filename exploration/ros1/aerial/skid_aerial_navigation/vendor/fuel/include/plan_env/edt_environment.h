#pragma once
#include <plan_env/sdf_map.h>
#include <memory>
#include <vector>
using std::vector;
namespace fast_planner {
// Minimal FUEL environment interface. Polynomial generation has no ESDF
// optimizer dependency; trajectories are explicitly swept-volume checked.
class EDTEnvironment {
 public:
  using Ptr = std::shared_ptr<EDTEnvironment>;
  std::shared_ptr<SDFMap> sdf_map_;
};
}
