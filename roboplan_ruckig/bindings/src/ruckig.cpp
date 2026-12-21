#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <roboplan/core/scene.hpp>
#include <roboplan_ruckig/ruckig.hpp>

#include <modules/ruckig.hpp>
#include <roboplan_bindings/expected.hpp>

namespace roboplan {

using namespace nanobind::literals;

void init_ruckig(nanobind::module_& m) {
  nanobind::enum_<RuckigControlInterface>(
      m, "RuckigControlInterface", "Control interface mode for Ruckig trajectory generation.")
      .value("Position", RuckigControlInterface::Position)
      .value("Velocity", RuckigControlInterface::Velocity);

  nanobind::enum_<RuckigSynchronization>(
      m, "RuckigSynchronization", "Multi-DOF synchronization strategy for Ruckig trajectories.")
      .value("Time", RuckigSynchronization::Time)
      .value("TimeIfNecessary", RuckigSynchronization::TimeIfNecessary)
      .value("Phase", RuckigSynchronization::Phase)
      .value("None_", RuckigSynchronization::None);

  nanobind::enum_<RuckigDurationDiscretization>(
      m, "RuckigDurationDiscretization", "Duration discretization mode for Ruckig trajectories.")
      .value("Continuous", RuckigDurationDiscretization::Continuous)
      .value("Discrete", RuckigDurationDiscretization::Discrete);

  nanobind::enum_<RuckigStatus>(m, "RuckigStatus", "Status returned by an online Ruckig step.")
      .value("Working", RuckigStatus::Working)
      .value("Finished", RuckigStatus::Finished);

  nanobind::class_<RuckigOptions>(m, "RuckigOptions",
                                  "Options controlling Ruckig jerk-limited trajectory generation.")
      .def(nanobind::init<>())
      .def(
          "__init__",
          [](RuckigOptions* self, double dt, RuckigControlInterface control_interface,
             RuckigSynchronization synchronization,
             RuckigDurationDiscretization duration_discretization, double velocity_scale,
             double acceleration_scale, double jerk_scale, std::optional<double> minimum_duration,
             std::optional<Eigen::VectorXd> max_velocity,
             std::optional<Eigen::VectorXd> max_acceleration,
             std::optional<Eigen::VectorXd> max_jerk, bool check_position_limits,
             bool check_collisions) {
            new (self) RuckigOptions{.dt = dt,
                                     .control_interface = control_interface,
                                     .synchronization = synchronization,
                                     .duration_discretization = duration_discretization,
                                     .velocity_scale = velocity_scale,
                                     .acceleration_scale = acceleration_scale,
                                     .jerk_scale = jerk_scale,
                                     .minimum_duration = minimum_duration,
                                     .max_velocity = std::move(max_velocity),
                                     .max_acceleration = std::move(max_acceleration),
                                     .max_jerk = std::move(max_jerk),
                                     .check_position_limits = check_position_limits,
                                     .check_collisions = check_collisions};
          },
          "dt"_a = 0.01, "control_interface"_a = RuckigControlInterface::Position,
          "synchronization"_a = RuckigSynchronization::Time,
          "duration_discretization"_a = RuckigDurationDiscretization::Continuous,
          "velocity_scale"_a = 1.0, "acceleration_scale"_a = 1.0, "jerk_scale"_a = 1.0,
          "minimum_duration"_a = nanobind::none(), "max_velocity"_a = nanobind::none(),
          "max_acceleration"_a = nanobind::none(), "max_jerk"_a = nanobind::none(),
          "check_position_limits"_a = true, "check_collisions"_a = false)
      .def_rw("dt", &RuckigOptions::dt,
              "Sample or control cycle time, in seconds. Must be strictly positive.")
      .def_rw("control_interface", &RuckigOptions::control_interface,
              "Control interface mode (Position or Velocity).")
      .def_rw("synchronization", &RuckigOptions::synchronization,
              "Multi-DOF synchronization strategy.")
      .def_rw("duration_discretization", &RuckigOptions::duration_discretization,
              "Trajectory duration discretization mode.")
      .def_rw("velocity_scale", &RuckigOptions::velocity_scale,
              "Scaling factor in (0, 1] applied to velocity limits.")
      .def_rw("acceleration_scale", &RuckigOptions::acceleration_scale,
              "Scaling factor in (0, 1] applied to acceleration limits.")
      .def_rw("jerk_scale", &RuckigOptions::jerk_scale,
              "Scaling factor in (0, 1] applied to jerk limits.")
      .def_rw("minimum_duration", &RuckigOptions::minimum_duration,
              "Optional minimum trajectory duration, in seconds.")
      .def_rw("max_velocity", &RuckigOptions::max_velocity,
              "Optional per-DOF maximum velocity override.")
      .def_rw("max_acceleration", &RuckigOptions::max_acceleration,
              "Optional per-DOF maximum acceleration override.")
      .def_rw("max_jerk", &RuckigOptions::max_jerk, "Optional per-DOF maximum jerk override.")
      .def_rw("check_position_limits", &RuckigOptions::check_position_limits,
              "Whether to check analytical position extrema against Scene limits.")
      .def_rw("check_collisions", &RuckigOptions::check_collisions,
              "Whether to collision check sampled states during offline generate().")
      .def("validate", unwrap_expected(&RuckigOptions::validate),
           "Validates option values, raising RuntimeError if invalid.");

  nanobind::class_<RuckigStepResult>(
      m, "RuckigStepResult", "Result of a single online TrajectoryGeneratorRuckig.update() step.")
      .def(nanobind::init<>())
      .def_rw("status", &RuckigStepResult::status, "Current status (Working or Finished).")
      .def_rw("state", &RuckigStepResult::state, "Next commanded joint state.")
      .def_rw("time", &RuckigStepResult::time, "Elapsed time on the active trajectory, in seconds.")
      .def_rw("duration", &RuckigStepResult::duration,
              "Total duration of the active trajectory, in seconds.")
      .def_rw("new_calculation", &RuckigStepResult::new_calculation,
              "True if a new trajectory was calculated during this update step.");

  nanobind::class_<TrajectoryGeneratorRuckig>(
      m, "TrajectoryGeneratorRuckig",
      "Jerk-limited online and offline trajectory generator wrapping Ruckig.")
      .def(nanobind::init<const std::shared_ptr<Scene>, const std::string&, const RuckigOptions&>(),
           "scene"_a, "group_name"_a = "", "options"_a = RuckigOptions{})
      .def("setOptions", unwrap_expected(&TrajectoryGeneratorRuckig::setOptions),
           "Updates the active options and resets the online update state.", "options"_a)
      .def("getOptions", &TrajectoryGeneratorRuckig::getOptions,
           nanobind::rv_policy::reference_internal, "Returns the currently configured options.")
      .def("reset", &TrajectoryGeneratorRuckig::reset,
           "Resets the online update state, forcing a fresh calculation on the next update().")
      .def("getJointNames", &TrajectoryGeneratorRuckig::getJointNames,
           nanobind::rv_policy::reference_internal,
           "Returns the actuated joint names handled by this generator.")
      .def("getDofs", &TrajectoryGeneratorRuckig::getDofs,
           "Returns the number of velocity degrees of freedom handled by this generator.")
      .def("generate", unwrap_expected(&TrajectoryGeneratorRuckig::generate),
           nanobind::call_guard<nanobind::gil_scoped_release>(),
           "Generates an offline jerk-limited trajectory from start to target.", "start"_a,
           "target"_a, "options"_a = nanobind::none())
      .def("update", unwrap_expected(&TrajectoryGeneratorRuckig::update),
           nanobind::call_guard<nanobind::gil_scoped_release>(),
           "Computes the next online step of duration options.dt toward target.", "current"_a,
           "target"_a);
}

}  // namespace roboplan
