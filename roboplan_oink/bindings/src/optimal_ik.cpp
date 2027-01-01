#include <functional>
#include <limits>
#include <optional>

#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/function.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <roboplan/core/scene.hpp>
#include <roboplan_oink/barriers/position_barrier.hpp>
#include <roboplan_oink/barriers/self_collision_barrier.hpp>
#include <roboplan_oink/constraints/acceleration_limit.hpp>
#include <roboplan_oink/constraints/position_limit.hpp>
#include <roboplan_oink/constraints/relative_pose.hpp>
#include <roboplan_oink/constraints/support_polygon.hpp>
#include <roboplan_oink/constraints/velocity_limit.hpp>
#include <roboplan_oink/optimal_ik.hpp>
#include <roboplan_oink/tasks/center_of_mass.hpp>
#include <roboplan_oink/tasks/configuration.hpp>
#include <roboplan_oink/tasks/frame.hpp>

#include <modules/optimal_ik.hpp>

namespace roboplan {

using namespace nanobind::literals;

namespace {

/// @brief RestartSampler as bound to Python.
/// @details nanobind copies arguments passed to a Python callback by reference, which a
/// SceneContext does not allow, but passes pointers without copying.
using PyRestartSampler =
    std::function<std::optional<Eigen::VectorXd>(const Eigen::VectorXd&, SceneContext*)>;

}  // namespace

void init_optimal_ik(nanobind::module_& m) {

  nanobind::class_<Task>(m, "Task", "Abstract base class for IK tasks.")
      .def_ro("gain", &Task::gain, "Task gain for low-pass filtering.")
      .def_ro("weight", &Task::weight, "Weight matrix for cost normalization.")
      .def_ro("lm_damping", &Task::lm_damping, "Levenberg-Marquardt damping.")
      .def_ro("priority", &Task::priority,
              "Priority level (1 = highest; lower priorities are projected into the nullspace of "
              "higher priorities).")
      .def_ro("num_variables", &Task::num_variables, "Number of optimization variables.")
      .def_rw("singularity_threshold", &Task::singularity_threshold,
              "Singular values of the weighted Jacobian below this are damped (0 = off).");

  nanobind::class_<FrameTaskOptions>(m, "FrameTaskOptions", "Parameters for FrameTask.")
      .def(nanobind::init<double, double, double, double, double, double, double, double, int,
                          double>(),
           "position_cost"_a = 1.0, "orientation_cost"_a = 1.0, "task_gain"_a = 1.0,
           "lm_damping"_a = 0.0, "position_saturation"_a = std::numeric_limits<double>::infinity(),
           "orientation_saturation"_a = std::numeric_limits<double>::infinity(),
           "position_tolerance"_a = 0.001, "orientation_tolerance"_a = 0.001, "priority"_a = 1,
           "singularity_threshold"_a = 0.0, "Constructor with custom parameters.")
      .def_rw("position_cost", &FrameTaskOptions::position_cost, "Position cost weight.")
      .def_rw("orientation_cost", &FrameTaskOptions::orientation_cost, "Orientation cost weight.")
      .def_rw("task_gain", &FrameTaskOptions::task_gain, "Task gain for low-pass filtering.")
      .def_rw("lm_damping", &FrameTaskOptions::lm_damping, "Levenberg-Marquardt damping.")
      .def_rw("position_saturation", &FrameTaskOptions::position_saturation,
              "Per-step cap on the position error norm (meters). Infinite = no cap.")
      .def_rw("orientation_saturation", &FrameTaskOptions::orientation_saturation,
              "Per-step cap on the orientation error norm (radians). Infinite = no cap.")
      .def_rw("position_tolerance", &FrameTaskOptions::position_tolerance,
              "Position error norm (meters) within which solveIterativeIk() treats the task as "
              "reached.")
      .def_rw("orientation_tolerance", &FrameTaskOptions::orientation_tolerance,
              "Orientation error norm (radians) within which solveIterativeIk() treats the task "
              "as reached.")
      .def_rw("priority", &FrameTaskOptions::priority,
              "Priority level (1 = highest). Tasks at higher priority numbers are projected "
              "into the nullspace of lower priority numbers. Must be >= 1.")
      .def_rw("singularity_threshold", &FrameTaskOptions::singularity_threshold,
              "Singular values of the weighted Jacobian W*J below this are damped, which bounds "
              "the step in near-singular directions. Lower priority levels may use the damped "
              "directions at a soft cost. 0 disables.");

  nanobind::class_<FrameTask, Task>(m, "FrameTask",
                                    "Task to reach a target pose for a specified frame.")
      .def(nanobind::init<const Oink&, const Scene&, const CartesianConfiguration&,
                          const FrameTaskOptions&>(),
           "oink"_a, "scene"_a, "target_pose"_a, "options"_a = FrameTaskOptions{})
      .def_ro("frame_name", &FrameTask::frame_name, "Name of the frame to control.")
      .def_ro("frame_id", &FrameTask::frame_id,
              "Index of the frame in the scene's Pinocchio model.")
      .def_ro("v_indices", &FrameTask::v_indices, "Velocity vector indices for the joint group.")
      .def_ro("target_pose", &FrameTask::target_pose, "Target pose for the frame.")
      .def_ro("position_saturation", &FrameTask::position_saturation,
              "Per-step cap on the position error norm (meters).")
      .def_ro("orientation_saturation", &FrameTask::orientation_saturation,
              "Per-step cap on the orientation error norm (radians).")
      .def("setTargetFrameTransform", &FrameTask::setTargetFrameTransform, "tform"_a,
           "Sets the target transform for this frame task.");

  nanobind::class_<ConfigurationTaskOptions>(m, "ConfigurationTaskOptions",
                                             "Parameters for ConfigurationTask.")
      .def(nanobind::init<double, double, double, int, bool>(), "task_gain"_a = 1.0,
           "lm_damping"_a = 0.0, "tolerance"_a = 0.001, "priority"_a = 1,
           "retarget_each_attempt"_a = false)
      .def_rw("task_gain", &ConfigurationTaskOptions::task_gain,
              "Task gain for low-pass filtering.")
      .def_rw("lm_damping", &ConfigurationTaskOptions::lm_damping, "Levenberg-Marquardt damping.")
      .def_rw("tolerance", &ConfigurationTaskOptions::tolerance,
              "Joint error norm (radians) within which solveIterativeIk() treats the task as "
              "reached.")
      .def_rw("priority", &ConfigurationTaskOptions::priority,
              "Priority level (1 = highest). Tasks at higher priority numbers are projected "
              "into the nullspace of lower priority numbers. Must be >= 1.")
      .def_rw("retarget_each_attempt", &ConfigurationTaskOptions::retarget_each_attempt,
              "Whether solveIterativeIk() sets the target to the configuration each attempt starts "
              "from, replacing the current one.");

  nanobind::class_<ConfigurationTask, Task>(m, "ConfigurationTask",
                                            "Task to reach a target joint configuration.")
      .def(nanobind::init<const Oink&, const Eigen::VectorXd&, const Eigen::VectorXd&,
                          const ConfigurationTaskOptions&>(),
           "oink"_a, "target_q"_a, "joint_weights"_a, "options"_a = ConfigurationTaskOptions{})
      .def_rw("target_q", &ConfigurationTask::target_q, "Target joint configuration.")
      .def_rw("joint_weights", &ConfigurationTask::joint_weights,
              "Weights for each joint in the configuration task.")
      .def_rw("retarget_each_attempt", &ConfigurationTask::retarget_each_attempt,
              "Whether solveIterativeIk() sets the target to the configuration each attempt starts "
              "from.")
      .def("setTargetConfiguration", &ConfigurationTask::setTargetConfiguration, "target"_a,
           "Sets the target joint configuration for this task, for runtime retargeting.");

  nanobind::class_<CenterOfMassTaskOptions>(m, "CenterOfMassTaskOptions",
                                            "Parameters for CenterOfMassTask.")
      .def(nanobind::init<Eigen::Vector3d, double, double, double, int>(),
           "cost"_a = Eigen::Vector3d(Eigen::Vector3d::Ones()), "task_gain"_a = 1.0,
           "lm_damping"_a = 0.0, "tolerance"_a = 0.001, "priority"_a = 1)
      .def_rw("cost", &CenterOfMassTaskOptions::cost,
              "Cost weight per world axis. Zero leaves an axis free.")
      .def_rw("task_gain", &CenterOfMassTaskOptions::task_gain, "Task gain for low-pass filtering.")
      .def_rw("lm_damping", &CenterOfMassTaskOptions::lm_damping, "Levenberg-Marquardt damping.")
      .def_rw("tolerance", &CenterOfMassTaskOptions::tolerance,
              "Error norm (meters) within which solveIterativeIk() treats the task as reached.")
      .def_rw("priority", &CenterOfMassTaskOptions::priority, "Priority level (1 = highest).");

  nanobind::class_<CenterOfMassTask, Task>(m, "CenterOfMassTask",
                                           "Task to reach a world-frame center of mass position.")
      .def(nanobind::init<const Oink&, const Eigen::Vector3d&, const CenterOfMassTaskOptions&>(),
           "oink"_a, "target"_a, "options"_a = CenterOfMassTaskOptions{})
      .def_rw("target", &CenterOfMassTask::target, "Target center of mass position.");

  nanobind::class_<Constraints>(m, "Constraints", "Abstract base class for IK constraints.");

  nanobind::class_<PositionLimit, Constraints>(m, "PositionLimit",
                                               "Constraint to enforce joint position limits.")
      .def(nanobind::init<const Oink&, double, const Eigen::VectorXd&, const Eigen::VectorXd&,
                          double>(),
           "oink"_a, "gain"_a = 1.0, "joint_lower_limits"_a = Eigen::VectorXd(),
           "joint_upper_limits"_a = Eigen::VectorXd(), "max_pullback"_a = 0.0,
           "Create a position limit constraint.\n\n"
           "Args:\n"
           "    oink: The Oink solver this constraint will be used with.\n"
           "    gain: Scaling factor for how aggressively to steer away from limits.\n"
           "    joint_lower_limits: Lower limits in group joint order (size num_variables).\n"
           "        If empty, the scene model's joint limits are used.\n"
           "    joint_upper_limits: Upper limits in group joint order (size num_variables).\n"
           "        If empty, the scene model's joint limits are used.\n"
           "    max_pullback: Maximum amount per step a joint outside the limits is pulled\n"
           "        back inside them (scaled by gain). 0 keeps joints outside the limits\n"
           "        from moving further out, without pulling them back. solveIterativeIk()\n"
           "        only accepts solutions within the limits, so set this above 0 whenever\n"
           "        the start, or a random restart, may be outside them.")
      .def_rw("config_limit_gain", &PositionLimit::config_limit_gain,
              "Gain for position limit enforcement.")
      .def_rw("max_pullback", &PositionLimit::max_pullback,
              "Maximum per-step pullback for joints outside the limits.");

  nanobind::class_<VelocityLimit, Constraints>(m, "VelocityLimit",
                                               "Constraint to enforce joint velocity limits.")
      .def(nanobind::init<const Oink&, double, const Eigen::VectorXd&>(), "oink"_a, "dt"_a,
           "v_max"_a)
      .def_rw("dt", &VelocityLimit::dt, "Time step for velocity calculation.")
      .def_rw("v_max", &VelocityLimit::v_max, "Maximum joint velocities.");

  nanobind::class_<AccelerationLimit, Constraints>(
      m, "AccelerationLimit",
      "Constraint to enforce joint acceleration limits by bounding the change in velocity\n"
      "between successive IK steps (plus a braking-distance term toward position limits, and\n"
      "optionally one toward the task target).\n"
      "Inspired by pink.limits.AccelerationLimit.")
      .def(nanobind::init<const Oink&, double, const Eigen::VectorXd&>(), "oink"_a, "dt"_a,
           "a_max"_a, "Create an acceleration limit with per-joint maximum accelerations.")
      .def("setLastVelocity", &AccelerationLimit::setLastVelocity, "v_prev"_a,
           "Record the velocity integrated on the previous step (delta_q_prev = v_prev * dt,\n"
           "reusing the constraint's dt). Call once per control step before solving so the\n"
           "acceleration bound is centered on the previous velocity.")
      .def("setTargetDisplacement", &AccelerationLimit::setTargetDisplacement, "delta_q_target"_a,
           "Enable the braking-distance bound toward the task target for the next solve.\n\n"
           "Pass the remaining joint displacement to the target, i.e., the step that would zero\n"
           "the task errors outright.\n"
           "Call once per control step, before solving.")
      .def("clearTargetDisplacement", &AccelerationLimit::clearTargetDisplacement,
           "Drop the target displacement, disabling the target braking bound.")
      .def("reset", &AccelerationLimit::reset,
           "Reset the previous-step displacement to zero and drop the target displacement\n"
           "(e.g. when the robot is at rest).")
      .def_rw("dt", &AccelerationLimit::dt, "Time step for acceleration calculation.")
      .def_rw("a_max", &AccelerationLimit::a_max, "Maximum joint accelerations.")
      .def_rw("delta_q_prev", &AccelerationLimit::delta_q_prev,
              "Displacement applied on the previous step.")
      .def_rw("delta_q_target", &AccelerationLimit::delta_q_target,
              "Remaining displacement to the task target, or None to disable target braking.");

  nanobind::class_<RelativePoseConstraint, Constraints>(
      m, "RelativePoseConstraint",
      "Constraint that keeps the pose of frame_b relative to frame_a within a per-axis\n"
      "position/orientation tolerance of target_pose (tolerances are in the target frame).")
      .def(nanobind::init<const Oink&, const Scene&, const std::string&, const std::string&,
                          const Eigen::Matrix4d&, double, const Eigen::Vector3d&,
                          const Eigen::Vector3d&>(),
           "oink"_a, "scene"_a, "frame_a"_a, "frame_b"_a, "target_pose"_a, "gain"_a = 1.0,
           "position_tolerance"_a = Eigen::Vector3d::Zero(),
           "orientation_tolerance"_a = Eigen::Vector3d::Zero(),
           "Create a relative pose constraint.\n\n"
           "Args:\n"
           "    oink: The Oink solver this constraint will be used with.\n"
           "    scene: The scene used to resolve the frame IDs.\n"
           "    frame_a: Name of the reference frame.\n"
           "    frame_b: Name of the constrained frame.\n"
           "    target_pose: Target pose of frame_b in frame_a (4x4).\n"
           "    gain: Fraction of the excess error to remove per step (0 < gain <= 1).\n"
           "    position_tolerance: Per-axis position tolerance (meters), in the target frame.\n"
           "    orientation_tolerance: Per-axis orientation tolerance (radians), in the target\n"
           "        frame. Use an infinite tolerance to leave an axis free.")
      .def_ro("frame_a", &RelativePoseConstraint::frame_a, "Reference frame name.")
      .def_ro("frame_b", &RelativePoseConstraint::frame_b, "Constrained frame name.")
      .def_rw("target_pose", &RelativePoseConstraint::target_pose,
              "Target pose of frame_b in frame_a (4x4).")
      .def_rw("gain", &RelativePoseConstraint::gain,
              "Fraction of the excess error to remove per step (0 < gain <= 1).")
      .def_rw("position_tolerance", &RelativePoseConstraint::position_tolerance,
              "Per-axis position tolerance (meters).")
      .def_rw("orientation_tolerance", &RelativePoseConstraint::orientation_tolerance,
              "Per-axis orientation tolerance (radians).");

  nanobind::class_<SupportPolygonConstraint, Constraints>(
      m, "SupportPolygonConstraint",
      "Constraint that keeps the center of mass over a support polygon on flat ground.")
      .def(nanobind::init<const Oink&, const Eigen::MatrixX2d&, double, double>(), "oink"_a,
           "contact_points"_a, "margin"_a = 0.0, "gain"_a = 1.0,
           "Create a support polygon constraint.\n\n"
           "Args:\n"
           "    oink: The Oink solver this constraint will be used with.\n"
           "    contact_points: World-frame xy positions of the contact points, one per row.\n"
           "    margin: Distance (meters) to shrink the polygon inward by.\n"
           "    gain: Fraction of the excess to remove per step (0 < gain <= 1).");

  nanobind::class_<Barrier>(m, "Barrier", "Abstract base class for Control Barrier Functions.")
      .def("getNumBarriers", &Barrier::getNumBarriers, "context"_a,
           "Get the number of barrier constraints.")
      .def_ro("gain", &Barrier::gain, "Barrier gain (gamma).")
      .def_ro("barrier_values", &Barrier::barrier_values, "h(q) values from the last evaluation.")
      .def_ro("dt", &Barrier::dt, "Timestep.")
      .def_ro("safe_displacement_gain", &Barrier::safe_displacement_gain,
              "Gain for safe displacement regularization.")
      .def_ro("safety_margin", &Barrier::safety_margin,
              "Conservative margin for hard constraints.");

  nanobind::class_<ConstraintAxisSelection>(m, "ConstraintAxisSelection",
                                            "Axis selection for position barrier constraints.")
      .def(nanobind::init<bool, bool, bool>(), "x"_a = true, "y"_a = true, "z"_a = true,
           "Constructor with axis enable flags.")
      .def_rw("x", &ConstraintAxisSelection::x, "Constrain X axis.")
      .def_rw("y", &ConstraintAxisSelection::y, "Constrain Y axis.")
      .def_rw("z", &ConstraintAxisSelection::z, "Constrain Z axis.");

  nanobind::class_<PositionBarrier, Barrier>(
      m, "PositionBarrier",
      "Position barrier constraint that keeps a frame within an axis-aligned bounding box.")
      .def(nanobind::init<const Oink&, const Scene&, const std::string&, const Eigen::Vector3d&,
                          const Eigen::Vector3d&, double, const ConstraintAxisSelection&, double,
                          double, double>(),
           "oink"_a, "scene"_a, "frame_name"_a, "p_min"_a, "p_max"_a, "dt"_a,
           "axis_selection"_a = ConstraintAxisSelection(), "gain"_a = 1.0,
           "safe_displacement_gain"_a = 1.0, "safety_margin"_a = 0.0,
           "Create a position barrier with optional axis selection.")
      .def("getFramePosition", &PositionBarrier::getFramePosition, "context"_a,
           "Get the current frame position in world coordinates.")
      .def_ro("frame_name", &PositionBarrier::frame_name, "Name of the constrained frame.")
      .def_ro("axis_selection", &PositionBarrier::axis_selection, "Axis selection for constraints.")
      .def_ro("p_min", &PositionBarrier::p_min, "Minimum position bounds.")
      .def_ro("p_max", &PositionBarrier::p_max, "Maximum position bounds.");

  nanobind::class_<SelfCollisionBarrierOptions>(m, "SelfCollisionBarrierOptions",
                                                "Parameters for SelfCollisionBarrier.")
      .def(nanobind::init<int, double, double, double, double, std::optional<double>>(),
           "n_collision_pairs"_a = 1, "gain"_a = 1.0, "safe_displacement_gain"_a = 1.0,
           "d_min"_a = 0.02, "safety_margin"_a = 0.0, "d_max"_a = std::optional<double>(0.25),
           "Constructor with custom parameters.")
      .def_rw("n_collision_pairs", &SelfCollisionBarrierOptions::n_collision_pairs,
              "Maximum number of closest collision pairs to constrain. Must be > 0; values above "
              "the scene's pair count are clipped.")
      .def_rw("gain", &SelfCollisionBarrierOptions::gain, "Barrier gain (gamma).")
      .def_rw("safe_displacement_gain", &SelfCollisionBarrierOptions::safe_displacement_gain,
              "Gain for safe displacement regularization.")
      .def_rw("d_min", &SelfCollisionBarrierOptions::d_min,
              "Minimum allowed distance between any pair of bodies. Must be non-negative.")
      .def_rw("safety_margin", &SelfCollisionBarrierOptions::safety_margin,
              "Conservative margin for hard constraint guarantee.")
      .def_rw(
          "d_max", &SelfCollisionBarrierOptions::d_max,
          "Maximum distance (meters) at which a collision pair is tracked; pairs whose bounding "
          "boxes are farther apart than this skip exact narrow-phase distance. Visibility / "
          "performance bound, not a separation limit. None disables culling.");

  nanobind::class_<SelfCollisionBarrier, Barrier>(
      m, "SelfCollisionBarrier",
      "Self-collision avoidance barrier based on coal collision pair distances.\n\n"
      "Constrains the closest `n_collision_pairs` collision pairs in the scene to remain at\n"
      "least `d_min` apart. Inspired by pink.barriers.SelfCollisionBarrier.")
      .def(nanobind::init<const Oink&, const Scene&, double, const SelfCollisionBarrierOptions&>(),
           nanobind::keep_alive<1, 2>(), "oink"_a, "scene"_a, "dt"_a,
           "options"_a = SelfCollisionBarrierOptions{}, "Create a self-collision barrier.")
      .def_ro("n_collision_pairs", &SelfCollisionBarrier::n_collision_pairs,
              "Number of closest collision pairs constrained (clipped to the scene's pair count).")
      .def_ro("d_min", &SelfCollisionBarrier::d_min,
              "Minimum allowed distance between any pair of bodies.")
      .def_ro(
          "d_max", &SelfCollisionBarrier::d_max,
          "Maximum distance (meters) at which a collision pair is tracked; pairs whose bounding "
          "boxes are farther apart than this skip exact narrow-phase distance. None disables "
          "culling.")
      .def_ro("closest_pair_indices", &SelfCollisionBarrier::closest_pair_indices,
              "Collision pair indices constrained in the last evaluation.");

  nanobind::class_<OinkSettings>(m, "OinkSettings", "Solver settings for the Oink QP (ProxQP).")
      .def(nanobind::init<>())
      .def_rw("eps_abs", &OinkSettings::eps_abs,
              "Absolute stopping tolerance on the primal/dual residuals.")
      .def_rw("eps_rel", &OinkSettings::eps_rel,
              "Relative stopping tolerance on the primal/dual residuals (0 disables it).")
      .def_rw("max_iter", &OinkSettings::max_iter, "Maximum number of solver iterations.")
      .def_rw("verbose", &OinkSettings::verbose, "Print solver internals to stdout.")
      .def_rw("warm_start", &OinkSettings::warm_start,
              "Warm start each solve with the previous solution (recommended for control loops).")
      .def_rw("primal_infeasibility_solving", &OinkSettings::primal_infeasibility_solving,
              "When the QP is primal-infeasible, solve the closest feasible problem in the\n"
              "least-squares sense instead of failing, so solveIk() always returns a usable\n"
              "displacement.");

  nanobind::class_<IterativeSolveOptions>(m, "IterativeSolveOptions",
                                          "Options for Oink.solveIterativeIk().")
      .def(nanobind::init<>())
      .def_rw("max_iters", &IterativeSolveOptions::max_iters,
              "Max iterations for one try of the solver.")
      .def_rw("max_time", &IterativeSolveOptions::max_time,
              "Max total computation time, in seconds.")
      .def_rw("max_restarts", &IterativeSolveOptions::max_restarts,
              "Maximum number of random restarts until success.")
      .def_rw("stagnation_improvement", &IterativeSolveOptions::stagnation_improvement,
              "An iteration counts as stagnant unless it shrinks the error to below this fraction "
              "of the best so far.")
      .def_rw("max_stagnant_iters", &IterativeSolveOptions::max_stagnant_iters,
              "Consecutive stagnant iterations after which an attempt gives up and restarts.")
      .def_rw("max_constraint_violation_norm",
              &IterativeSolveOptions::max_constraint_violation_norm,
              "The maximum norm of any constraint violation at the solution.")
      .def_rw("regularization", &IterativeSolveOptions::regularization,
              "Tikhonov regularization weight passed to each solveIk() step.")
      .def_rw("check_collisions", &IterativeSolveOptions::check_collisions,
              "Whether to also require the solution to be collision-free over every collision "
              "pair.")
      .def_rw("fast_return", &IterativeSolveOptions::fast_return,
              "If true, returns the first configuration within the tolerances; otherwise keeps "
              "iterating while the error still improves.")
      .def_prop_rw(
          "restart_sampler",
          [](const IterativeSolveOptions& self) -> PyRestartSampler {
            if (!self.restart_sampler) {
              return {};
            }
            return [sampler = self.restart_sampler](const Eigen::VectorXd& q_start,
                                                    SceneContext* context) {
              return sampler(q_start, *context);
            };
          },
          [](IterativeSolveOptions& self, PyRestartSampler sampler) {
            if (!sampler) {
              self.restart_sampler = {};
              return;
            }
            self.restart_sampler = [sampler = std::move(sampler)](const Eigen::VectorXd& q_start,
                                                                  SceneContext& context) {
              return sampler(q_start, &context);
            };
          },
          nanobind::for_setter(nanobind::arg("sampler").none()),
          "Function of (q_start, context) that samples the full configuration each restart starts "
          "from, or returns None to skip the restart. Draw from the context's RNG for "
          "Oink.setRngSeed() to apply, and do not keep the context after returning. If None, all "
          "the joints of the group are randomized.");

  nanobind::class_<Oink>(m, "Oink", "Optimal Inverse Kinematics solver.")
      .def(nanobind::init<const Scene&, const std::string&>(), nanobind::keep_alive<1, 2>(),
           "scene"_a, "group_name"_a, "Constructor for a named joint group.")
      .def(nanobind::init<const Scene&>(), nanobind::keep_alive<1, 2>(), "scene"_a,
           "Constructor for the full robot (all joints).")
      .def(nanobind::init<const Scene&, const std::string&, const OinkSettings&>(),
           nanobind::keep_alive<1, 2>(), "scene"_a, "group_name"_a, "settings"_a,
           "Constructor for a named joint group with custom solver settings.")
      .def(nanobind::init<const Scene&, const OinkSettings&>(), nanobind::keep_alive<1, 2>(),
           "scene"_a, "settings"_a, "Constructor for the full robot with custom solver settings.")
      .def_rw("settings", &Oink::settings,
              "QP solver settings. warm_start applies on every solve; the rest take effect when a "
              "priority level's solver is rebuilt (i.e., when its QP dimensions change).")
      .def_ro("num_variables", &Oink::num_variables, "Number of optimization variables.")
      .def_ro("joint_names", &Oink::joint_names, "Names of the joints in the joint group.")
      .def_ro("q_indices", &Oink::q_indices, "Position indices of the joint group.")
      .def_ro("v_indices", &Oink::v_indices, "Velocity indices of the joint group.")
      .def(
          "solveIk",
          [](Oink& self, const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
             const std::vector<std::shared_ptr<Constraints>>& constraints,
             const std::vector<std::shared_ptr<Barrier>>& barriers,
             nanobind::DRef<Eigen::VectorXd> delta_q, double regularization) {
            auto result =
                self.solveIk(scene, tasks, constraints, barriers, delta_q, regularization);
            if (!result.has_value()) {
              throw std::runtime_error("IK solve failed: " + result.error());
            }
          },
          "scene"_a, "tasks"_a, "constraints"_a, "barriers"_a, "delta_q"_a,
          "regularization"_a = 1e-12,
          "Solve inverse kinematics for tasks, constraints, and barriers.\n\n"
          "Solves one QP per task priority level, highest first, each restricted to the\n"
          "nullspace of the levels above, minimizing weighted task errors subject to the\n"
          "constraints and barriers. Writes the result into delta_q.\n\n"
          "Args:\n"
          "    tasks: List of weighted tasks to optimize for.\n"
          "    constraints: List of constraints to satisfy.\n"
          "    barriers: List of barrier functions for safety constraints.\n"
          "    delta_q: Pre-allocated numpy array for output (size = num_variables).\n"
          "             Must be a contiguous float64 array. Modified in-place.\n"
          "    regularization: Tikhonov regularization weight for the QP Hessian\n"
          "                    (default: 1e-12). Higher values improve numerical stability\n"
          "                    but may reduce task tracking accuracy.\n\n"
          "Raises:\n"
          "    RuntimeError: If the QP solver fails to find a solution.\n\n"
          "Example:\n"
          "    delta_q = np.zeros(oink.num_variables)\n"
          "    oink.solveIk(scene, tasks, constraints, barriers, delta_q)")
      .def(
          "solveIk",
          [](Oink& self, const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
             nanobind::DRef<Eigen::VectorXd> delta_q, double regularization) {
            auto result = self.solveIk(scene, tasks, delta_q, regularization);
            if (!result.has_value()) {
              throw std::runtime_error("IK solve failed: " + result.error());
            }
          },
          "scene"_a, "tasks"_a, "delta_q"_a, "regularization"_a = 1e-12,
          "Solve inverse kinematics for tasks only (no constraints or barriers).\n\n"
          "Args:\n"
          "    tasks: List of weighted tasks to optimize for.\n"
          "    delta_q: Pre-allocated numpy array for output (size = num_variables).\n"
          "    regularization: Tikhonov regularization weight (default: 1e-12).")
      .def(
          "solveIk",
          [](Oink& self, const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
             const std::vector<std::shared_ptr<Constraints>>& constraints,
             nanobind::DRef<Eigen::VectorXd> delta_q, double regularization) {
            auto result = self.solveIk(scene, tasks, constraints, delta_q, regularization);
            if (!result.has_value()) {
              throw std::runtime_error("IK solve failed: " + result.error());
            }
          },
          "scene"_a, "tasks"_a, "constraints"_a, "delta_q"_a, "regularization"_a = 1e-12,
          "Solve inverse kinematics for tasks with constraints (no barriers).\n\n"
          "Args:\n"
          "    tasks: List of weighted tasks to optimize for.\n"
          "    constraints: List of constraints to satisfy.\n"
          "    delta_q: Pre-allocated numpy array for output (size = num_variables).\n"
          "    regularization: Tikhonov regularization weight (default: 1e-12).")
      .def(
          "solveIk",
          [](Oink& self, const Scene& scene, const std::vector<std::shared_ptr<Task>>& tasks,
             const std::vector<std::shared_ptr<Barrier>>& barriers,
             nanobind::DRef<Eigen::VectorXd> delta_q, double regularization) {
            auto result = self.solveIk(scene, tasks, barriers, delta_q, regularization);
            if (!result.has_value()) {
              throw std::runtime_error("IK solve failed: " + result.error());
            }
          },
          "scene"_a, "tasks"_a, "barriers"_a, "delta_q"_a, "regularization"_a = 1e-12,
          "Solve inverse kinematics for tasks with barriers (no constraints).\n\n"
          "Args:\n"
          "    tasks: List of weighted tasks to optimize for.\n"
          "    barriers: List of barrier functions for safety constraints.\n"
          "    delta_q: Pre-allocated numpy array for output (size = num_variables).\n"
          "    regularization: Tikhonov regularization weight (default: 1e-12).")
      .def(
          "solveIk",
          [](Oink& self, const Eigen::VectorXd& q, const std::vector<std::shared_ptr<Task>>& tasks,
             const std::vector<std::shared_ptr<Constraints>>& constraints,
             const std::vector<std::shared_ptr<Barrier>>& barriers,
             nanobind::DRef<Eigen::VectorXd> delta_q, double regularization) {
            auto result = self.solveIk(q, tasks, constraints, barriers, delta_q, regularization);
            if (!result.has_value()) {
              throw std::runtime_error("IK solve failed: " + result.error());
            }
          },
          "q"_a, "tasks"_a, "constraints"_a, "barriers"_a, "delta_q"_a, "regularization"_a = 1e-12,
          "Solve inverse kinematics at an explicitly supplied configuration.\n\n"
          "The primary entry point; the scene overloads call this with the scene's current\n"
          "joint positions. Prefer it when several solvers run at once, since q never goes\n"
          "through the shared Scene.\n\n"
          "Args:\n"
          "    q: Configuration to solve at (size model.nq).\n"
          "    tasks: List of weighted tasks to optimize for.\n"
          "    constraints: List of constraints to satisfy.\n"
          "    barriers: List of barrier functions for safety constraints.\n"
          "    delta_q: Pre-allocated numpy array for output (size = num_variables).\n"
          "    regularization: Tikhonov regularization weight (default: 1e-12).\n\n"
          "Raises:\n"
          "    RuntimeError: If the QP solver fails to find a solution.\n\n"
          "Example:\n"
          "    q = np.array(scene.getCurrentJointPositions())\n"
          "    oink.solveIk(q, tasks, constraints, barriers, delta_q)")
      .def(
          "solveIk",
          [](Oink& self, const Eigen::VectorXd& q, const std::vector<std::shared_ptr<Task>>& tasks,
             const std::vector<std::shared_ptr<Constraints>>& constraints,
             nanobind::DRef<Eigen::VectorXd> delta_q, double regularization) {
            auto result = self.solveIk(q, tasks, constraints, {}, delta_q, regularization);
            if (!result.has_value()) {
              throw std::runtime_error("IK solve failed: " + result.error());
            }
          },
          "q"_a, "tasks"_a, "constraints"_a, "delta_q"_a, "regularization"_a = 1e-12,
          "Solve inverse kinematics at an explicitly supplied configuration, with constraints "
          "and no barriers.\n\n"
          "Args:\n"
          "    q: Configuration to solve at (size model.nq).\n"
          "    tasks: List of weighted tasks to optimize for.\n"
          "    constraints: List of constraints to satisfy.\n"
          "    delta_q: Pre-allocated numpy array for output (size = num_variables).\n"
          "    regularization: Tikhonov regularization weight (default: 1e-12).")
      .def(
          "solveIterativeIk",
          [](Oink& self, const Eigen::VectorXd& q_start,
             const std::vector<std::shared_ptr<Task>>& goal_tasks,
             const std::vector<std::shared_ptr<Task>>& extra_tasks,
             const std::vector<std::shared_ptr<Constraints>>& constraints,
             const std::vector<std::shared_ptr<Barrier>>& barriers,
             const IterativeSolveOptions& options) {
            auto result = self.solveIterativeIk(q_start, goal_tasks, extra_tasks, constraints,
                                                barriers, options);
            if (!result) {
              throw std::runtime_error("Iterative IK solve failed: " + result.error());
            }
            return *result;
          },
          nanobind::call_guard<nanobind::gil_scoped_release>(), "q_start"_a, "goal_tasks"_a,
          "extra_tasks"_a = std::vector<std::shared_ptr<Task>>{},
          "constraints"_a = std::vector<std::shared_ptr<Constraints>>{},
          "barriers"_a = std::vector<std::shared_ptr<Barrier>>{},
          "options"_a = IterativeSolveOptions{},
          "Iterates solveIk() from q_start until every goal task is reached, with random "
          "restarts. Returns the full configuration; raises RuntimeError on failure.")
      .def("refreshContext", &Oink::refreshContext,
           "Re-snapshots the solver's collision context from its scene.")
      .def("setRngSeed", &Oink::setRngSeed,
           "Sets the seed for the random number generator (RNG)  for random restarts.", "seed"_a)
      .def(
          "enforceBarriers",
          [](Oink& self, const Eigen::VectorXd& q,
             const std::vector<std::shared_ptr<Barrier>>& barriers,
             nanobind::DRef<Eigen::VectorXd> delta_q, double tolerance) {
            auto result = self.enforceBarriers(q, barriers, delta_q, tolerance);
            if (!result.has_value()) {
              throw std::runtime_error("Barrier enforcement failed: " + result.error());
            }
          },
          "q"_a, "barriers"_a, "delta_q"_a, "tolerance"_a = 0.0,
          "Validate delta_q against barriers at an explicitly supplied configuration.\n\n"
          "As with solveIk, the primary entry point; the scene overload forwards here.\n\n"
          "Args:\n"
          "    q: Configuration to evaluate at (size model.nq).\n"
          "    barriers: List of barrier functions to check.\n"
          "    delta_q: Full-model displacement to validate (size model.nv), modified in place.\n"
          "    tolerance: Barrier violation tolerance (default: 0.0).")
      .def(
          "enforceBarriers",
          [](Oink& self, const Scene& scene, const std::vector<std::shared_ptr<Barrier>>& barriers,
             nanobind::DRef<Eigen::VectorXd> delta_q, double tolerance) {
            auto result = self.enforceBarriers(scene, barriers, delta_q, tolerance);
            if (!result.has_value()) {
              throw std::runtime_error("Barrier enforcement failed: " + result.error());
            }
          },
          "scene"_a, "barriers"_a, "delta_q"_a, "tolerance"_a = 0.0,
          "Validate delta_q against barriers using forward kinematics.\n\n"
          "Post-solve safety check: evaluates the barriers at q + delta_q and, for every\n"
          "barrier that would be violated (and not improved by the step), zeroes the joints\n"
          "that affect it. Backs up the QP's linearized CBF constraint where its error is\n"
          "large (e.g., large jumps or near-boundary configurations).\n\n"
          "Args:\n"
          "    scene: The scene; the check runs at its current joint positions.\n"
          "    barriers: List of barrier functions to check.\n"
          "    delta_q: Full-model displacement to validate (size = model.nv, not the\n"
          "             group's num_variables). Modified in place. Use\n"
          "             scene.toFullJointVelocities(group_name, delta_q_group) to scatter a\n"
          "             group-sized solveIk() result into the full vector.\n"
          "    tolerance: Tolerance for barrier violation detection. A barrier is considered\n"
          "               violated if h(q + delta_q) < -tolerance. Default is 0.0.\n\n"
          "Raises:\n"
          "    RuntimeError: If barrier evaluation fails (e.g., frame not found).\n\n"
          "Example:\n"
          "    delta_q = np.zeros(oink.num_variables)\n"
          "    oink.solveIk(scene, tasks, constraints, barriers, delta_q)\n"
          "    delta_q_full = scene.toFullJointVelocities(group_name, delta_q)\n"
          "    oink.enforceBarriers(scene, barriers, delta_q_full)\n"
          "    q_next = scene.integrate(scene.getCurrentJointPositions(), delta_q_full)");
}

}  // namespace roboplan
