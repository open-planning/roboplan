#include <nanobind/nanobind.h>

#include <modules/ruckig.hpp>

namespace roboplan {

// Compiled extension backing the `roboplan.ruckig` Python package.
NB_MODULE(_ruckig_ext, m) {
  m.attr("__version__") = ROBOPLAN_VERSION;

  // Ensure core types (e.g. Scene, JointConfiguration, JointTrajectory) are registered first.
  nanobind::module_::import_("roboplan.core");

  init_ruckig(m);
}

}  // namespace roboplan
