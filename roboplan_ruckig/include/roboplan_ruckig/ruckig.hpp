#pragma once

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <tl/expected.hpp>

#include <roboplan/core/scene.hpp>
#include <roboplan/core/types.hpp>

namespace roboplan {

/// @brief Control interface mode for Ruckig trajectory generation.
enum class RuckigControlInterface {
  /// @brief Full position, velocity, and acceleration control over the kinematic state.
  Position,
  /// @brief Velocity control: ignores current/target positions and velocity limits.
  Velocity,
};

/// @brief Multi-DOF synchronization strategy for Ruckig trajectory generation.
enum class RuckigSynchronization {
  /// @brief Always synchronize all DOFs to reach the target at the same time.
  Time,
  /// @brief Synchronize only when necessary (e.g. non-zero target velocity or acceleration).
  TimeIfNecessary,
  /// @brief Phase synchronize DOFs when possible (straight-line motion), else fall back to Time.
  Phase,
  /// @brief Calculate every DOF independently without synchronization.
  None,
};

/// @brief Duration discretization mode for Ruckig trajectory generation.
enum class RuckigDurationDiscretization {
  /// @brief Allow any continuous synchronization duration.
  Continuous,
  /// @brief Force synchronization duration to be an exact integer multiple of `dt`.
  Discrete,
};

/// @brief Status returned by an online Ruckig update step.
enum class RuckigStatus {
  /// @brief Trajectory is still executing toward the target state.
  Working,
  /// @brief Trajectory has reached its target state.
  Finished,
};

/// @brief Options controlling Ruckig jerk-limited trajectory generation.
struct RuckigOptions {
  /// @brief Sample or control cycle time, in seconds. Must be strictly positive.
  double dt = 0.01;

  /// @brief Control interface mode (Position or Velocity).
  RuckigControlInterface control_interface = RuckigControlInterface::Position;

  /// @brief Multi-DOF synchronization strategy.
  RuckigSynchronization synchronization = RuckigSynchronization::Time;

  /// @brief Trajectory duration discretization mode.
  RuckigDurationDiscretization duration_discretization = RuckigDurationDiscretization::Continuous;

  /// @brief Scaling factor in (0, 1] applied to velocity limits.
  double velocity_scale = 1.0;

  /// @brief Scaling factor in (0, 1] applied to acceleration limits.
  double acceleration_scale = 1.0;

  /// @brief Scaling factor in (0, 1] applied to jerk limits.
  double jerk_scale = 1.0;

  /// @brief Optional minimum trajectory duration, in seconds. If set, must be finite and >= 0.
  std::optional<double> minimum_duration = std::nullopt;

  /// @brief Optional per-DOF maximum velocity override (sized to the group's velocity DOFs).
  /// @details When unset, finite limits are read from the Scene.
  std::optional<Eigen::VectorXd> max_velocity = std::nullopt;

  /// @brief Optional per-DOF maximum acceleration override (sized to the group's velocity DOFs).
  /// @details When unset, finite limits are read from the Scene.
  std::optional<Eigen::VectorXd> max_acceleration = std::nullopt;

  /// @brief Optional per-DOF maximum jerk override (sized to the group's velocity DOFs).
  /// @details When unset, finite limits are read from the Scene.
  std::optional<Eigen::VectorXd> max_jerk = std::nullopt;

  /// @brief Whether to check analytical position extrema against the Scene's position limits.
  /// @details Applies only in Position control interface mode.
  bool check_position_limits = true;

  /// @brief Whether to collision check sampled states during offline generate().
  bool check_collisions = false;

  /// @brief Validates option values (dt, scales, minimum_duration, and finite positive overrides).
  /// @return Void on success, else a string describing the first invalid option.
  tl::expected<void, std::string> validate() const;
};

/// @brief Result of a single online TrajectoryGeneratorRuckig::update() step.
struct RuckigStepResult {
  /// @brief Current execution status (Working or Finished).
  RuckigStatus status = RuckigStatus::Working;

  /// @brief Next commanded joint state (group joint_names, Pinocchio-expanded positions,
  /// velocities, and accelerations).
  JointConfiguration state;

  /// @brief Elapsed time on the active trajectory, in seconds.
  double time = 0.0;

  /// @brief Total duration of the active trajectory, in seconds.
  double duration = 0.0;

  /// @brief True if a new trajectory was calculated during this update step.
  bool new_calculation = false;
};

/// @brief Jerk-limited online and offline trajectory generator wrapping the Ruckig library.
/// @details Supports point-to-point trajectories with arbitrary initial and final velocities and
/// accelerations, velocity-control mode (e.g. smooth stopping), and real-time step-by-step updates.
/// Uses the PIMPL idiom so Ruckig headers are not exposed in the public API.
///
/// @note Mimic joints in the group are skipped (they follow their mimicked joint). Revolute,
/// prismatic, continuous, and planar joints are supported. Continuous joints and planar headings
/// use shortest-path unwrapping, and planar velocities/accelerations are converted between
/// Pinocchio's body frame and collapsed world (x, y, theta) coordinates. Floating joints are not
/// supported.
class TrajectoryGeneratorRuckig {
public:
  /// @brief Constructs a Ruckig trajectory generator for a joint group.
  /// @param scene Pointer to the scene supplying robot model, limits, and collision geometry.
  /// @param group_name Name of the joint group to plan for. Empty string means the full robot.
  /// @param options Default options used by update() and by generate() when no per-call options
  /// are passed.
  /// @throws std::runtime_error if the group cannot be resolved, contains unsupported joint types
  /// (floating), or if `options` is invalid.
  TrajectoryGeneratorRuckig(const std::shared_ptr<Scene> scene, std::string group_name = "",
                            RuckigOptions options = {});

  /// @brief Out-of-line destructor (required by PIMPL).
  ~TrajectoryGeneratorRuckig();

  TrajectoryGeneratorRuckig(const TrajectoryGeneratorRuckig&) = delete;
  TrajectoryGeneratorRuckig& operator=(const TrajectoryGeneratorRuckig&) = delete;
  TrajectoryGeneratorRuckig(TrajectoryGeneratorRuckig&&) = delete;
  TrajectoryGeneratorRuckig& operator=(TrajectoryGeneratorRuckig&&) = delete;

  /// @brief Updates the active options and resets the online update state.
  /// @param options New options to apply.
  /// @return Void on success, else a string describing the validation error.
  tl::expected<void, std::string> setOptions(const RuckigOptions& options);

  /// @brief Returns the currently configured options.
  const RuckigOptions& getOptions() const;

  /// @brief Resets the online update state, forcing a fresh calculation on the next update().
  void reset();

  /// @brief Returns the actuated joint names handled by this generator (mimic joints excluded).
  const std::vector<std::string>& getJointNames() const;

  /// @brief Returns the number of velocity degrees of freedom handled by this generator.
  size_t getDofs() const;

  /// @brief Generates an offline jerk-limited trajectory from `start` to `target`.
  /// @details Does not mutate the internal state used by online update() calls.
  /// @param start Starting joint configuration (positions in Pinocchio group layout; empty
  /// velocities/accelerations default to zero).
  /// @param target Target joint configuration (positions in Pinocchio group layout; empty
  /// velocities/accelerations default to zero).
  /// @param options Optional per-call options overriding the generator's stored options.
  /// @return The sampled JointTrajectory on success, else a string describing the error.
  tl::expected<JointTrajectory, std::string>
  generate(const JointConfiguration& start, const JointConfiguration& target,
           const std::optional<RuckigOptions>& options = std::nullopt);

  /// @brief Computes the next online step of duration `options.dt` toward `target`.
  /// @details Recalculates the underlying Ruckig trajectory automatically on the first call,
  /// after reset()/setOptions(), or when the input state/target changes.
  /// @param current Current joint configuration (positions in Pinocchio group layout; empty
  /// velocities/accelerations default to zero).
  /// @param target Target joint configuration (positions in Pinocchio group layout; empty
  /// velocities/accelerations default to zero).
  /// @return The step result on success, else a string describing the error.
  tl::expected<RuckigStepResult, std::string> update(const JointConfiguration& current,
                                                     const JointConfiguration& target);

private:
  /// @brief Validates limit override sizes against `dofs_`.
  tl::expected<void, std::string> validateOptionSizes(const RuckigOptions& options) const;

  /// @brief Resolves effective positive finite velocity, acceleration, and jerk limits.
  tl::expected<void, std::string> resolveEffectiveLimits(const RuckigOptions& options,
                                                         std::vector<double>& max_vel,
                                                         std::vector<double>& max_acc,
                                                         std::vector<double>& max_jerk) const;

  /// @brief Pointer to the planning scene.
  std::shared_ptr<Scene> scene_;

  /// @brief Name of the planning joint group.
  std::string group_name_;

  /// @brief Active generator options.
  RuckigOptions options_;

  /// @brief Actuated joint names in the group (excluding mimic joints).
  std::vector<std::string> joint_names_;

  /// @brief Per-DOF display names matching `dofs_` (planar joints expand to [x], [y], [theta]).
  std::vector<std::string> dof_names_;

  /// @brief Number of velocity DOFs (matches collapsed position DOFs for supported joints).
  size_t dofs_{0};

  /// @brief Position indices of the group in the full Pinocchio configuration vector.
  Eigen::VectorXi q_indices_;

  /// @brief Indices of continuous joints and planar headings in collapsed/velocity DOF coordinates.
  std::vector<size_t> continuous_dof_indices_;

  /// @brief Indices of each planar joint's x coordinate in collapsed/velocity DOF coordinates.
  std::vector<size_t> planar_dof_indices_;

  /// @brief Per-DOF flag indicating whether position limits apply (false for continuous joints
  /// and planar headings).
  std::vector<bool> bounded_dof_mask_;

  /// @brief Cached lower position limits (collapsed layout).
  Eigen::VectorXd pos_lower_;

  /// @brief Cached upper position limits (collapsed layout).
  Eigen::VectorXd pos_upper_;

  /// @brief Cached symmetric velocity limits from the Scene.
  Eigen::VectorXd vel_limit_;

  /// @brief Cached symmetric acceleration limits from the Scene.
  Eigen::VectorXd acc_limit_;

  /// @brief Cached symmetric jerk limits from the Scene.
  Eigen::VectorXd jerk_limit_;

  /// @brief Opaque implementation holding Ruckig objects and online state scratch.
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace roboplan
