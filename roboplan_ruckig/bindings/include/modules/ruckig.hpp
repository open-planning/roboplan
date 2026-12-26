#pragma once

#include <nanobind/nanobind.h>

namespace roboplan {

/// @brief Initializes Python bindings for the Ruckig trajectory generator.
/// @param m The nanobind module.
void init_ruckig(nanobind::module_& m);

}  // namespace roboplan
