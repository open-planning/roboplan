#pragma once

#include <Eigen/Dense>

#include <roboplan/core/scene.hpp>
#include <roboplan_oink/optimal_ik.hpp>

namespace roboplan {

/// @brief ConfigurationTask configuration.
struct ConfigurationTaskOptions {
  /// @brief Task gain for low-pass filtering (default: 1.0).
  double task_gain = 1.0;

  /// @brief Levenberg-Marquardt damping for regularization (default: 0.0).
  double lm_damping = 0.0;

  /// @brief Joint error norm (radians) within which Oink::solveIterativeIk() treats the task as
  /// reached. Joints with zero weight are ignored.
  double tolerance = 0.001;

  /// @brief Priority level (default: 1). Tasks at higher priority numbers are projected
  /// into the nullspace of all lower priority numbers. Must be >= 1.
  int priority = 1;

  /// @brief Whether Oink::solveIterativeIk() sets the target to the configuration each attempt
  /// starts from, replacing the current one (default: false). As an extra task, this keeps the
  /// joints that the goals leave free near the start, or near the random seed of each restart.
  bool retarget_each_attempt = false;
};

/// @brief Task for tracking a target joint configuration.
///
/// Computes the error between a target configuration and the current configuration in the
/// tangent space, for joint-space tracking with per-joint weights.
///
/// The task owns pre-allocated storage for its nv×nv Jacobian and nv error vector,
/// allocated at construction time to avoid runtime allocations during IK solving.
struct ConfigurationTask : public Task {
  /// @brief Target joint configuration to reach.
  Eigen::VectorXd target_q;

  /// @brief Per-joint weights for cost function (one per group velocity DOF).
  Eigen::VectorXd joint_weights;

  /// @brief Convergence tolerance for Oink::solveIterativeIk().
  double tolerance;

  /// @brief Whether startAttempt() retargets the task to the configuration the attempt
  /// starts from.
  bool retarget_each_attempt;

  /// @brief Position indices of the joint group.
  Eigen::VectorXi q_indices;

  /// @brief Velocity indices of the joint group.
  Eigen::VectorXi v_indices;

  // computeError() scratch: the full-model target and the tangent-space difference to it.
  Eigen::VectorXd q_target_full;
  Eigen::VectorXd full_diff;

  /// @brief Constructs a ConfigurationTask for tracking a target configuration.
  ///
  /// Pre-allocates storage for the (nv_group × nv_group) Jacobian and nv_group error vector.
  ///
  /// @param oink The Oink solver this task will be used with (provides q_indices, v_indices).
  /// @param target_q The target joint configuration for the group (size oink.q_indices.size()).
  /// @param joint_weights Per-joint weights for the group joints. Size must equal
  ///        oink.num_variables. All weights must be non-negative.
  /// @param options Optional task options.
  /// @throws std::invalid_argument if joint_weights size doesn't match oink.num_variables
  ///         or if any joint weight is negative.
  ConfigurationTask(const Oink& oink, const Eigen::VectorXd& target_q,
                    const Eigen::VectorXd& joint_weights,
                    const ConfigurationTaskOptions& options = {});

  /// @brief Sets the target joint configuration for this task.
  ///
  /// Retargets the task at runtime (e.g., to follow a sequence of joint targets) without
  /// reconstructing it. Mirrors FrameTask::setTargetFrameTransform.
  ///
  /// @param target The new target joint configuration (size must equal q_indices.size()).
  /// @throws std::invalid_argument if target size doesn't match the group's q_indices size.
  void setTargetConfiguration(const Eigen::VectorXd& target);

  /// @brief Computes the configuration space error.
  ///
  ///     error = pinocchio::difference(model, q_current, q_target)
  ///
  /// @param context The context supplying the configuration and the frame placements to read.
  /// @return Void if successful, else an error message string.
  tl::expected<void, std::string> computeError(const SceneContext& context) override;

  double normalizedError() const override;

  /// @brief Sets the target to the group's positions in `q_attempt_start` if
  /// retarget_each_attempt is set.
  void startAttempt(const Eigen::VectorXd& q_attempt_start) override;

  /// @brief Computes the task Jacobian for the configuration task.
  ///
  /// The task Jacobian J(q) ∈ ℝ^(nv × nv) is the negative identity matrix (-I).
  /// The negative sign ensures that the QP formulation (minimize ||J*dq + α*e||²)
  /// produces movement toward the target configuration.
  ///
  /// Results are stored in jacobian_container.
  ///
  /// @param context The context supplying the configuration and the kinematics scratch to write.
  /// @return Void if successful, else an error message string.
  tl::expected<void, std::string> computeJacobian(const SceneContext& context) override;

  /// @brief Creates a diagonal weight matrix from per-joint weights.
  ///
  /// The weight matrix W ∈ ℝ^(nv × nv) is constructed as:
  ///     W = diag(√joint_weights[i])
  ///
  /// @param joint_weights Per-joint weight vector.
  /// @return A nv×nv diagonal weight matrix.
  static Eigen::MatrixXd createWeightMatrix(const Eigen::VectorXd& joint_weights);
};

}  // namespace roboplan
