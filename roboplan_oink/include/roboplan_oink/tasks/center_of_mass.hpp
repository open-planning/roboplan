#pragma once

#include <Eigen/Dense>

#include <roboplan_oink/optimal_ik.hpp>

namespace roboplan {

/// @brief CenterOfMassTask configuration.
struct CenterOfMassTaskOptions {
  /// @brief Cost weight per world axis. Zero leaves an axis free, such as the height.
  Eigen::Vector3d cost = Eigen::Vector3d::Ones();

  /// @brief Task gain for low-pass filtering.
  double task_gain = 1.0;

  /// @brief Levenberg-Marquardt damping for regularization.
  double lm_damping = 0.0;

  /// @brief Error norm (meters) within which Oink::solveIterativeIk() treats the task as reached.
  double tolerance = 0.001;

  /// @brief Priority level. Must be >= 1.
  int priority = 1;
};

/// @brief Task for tracking a world-frame center of mass position.
struct CenterOfMassTask : public Task {
  CenterOfMassTask(const Oink& oink, const Eigen::Vector3d& target,
                   const CenterOfMassTaskOptions& options = {});

  tl::expected<void, std::string> computeError(const SceneContext& context) override;
  double normalizedError() const override;
  tl::expected<void, std::string> computeJacobian(const SceneContext& context) override;

  /// @brief Target center of mass position, in the world frame.
  Eigen::Vector3d target;

  /// @brief Convergence tolerance for Oink::solveIterativeIk().
  double tolerance;

  /// @brief Velocity indices of the joint group.
  Eigen::VectorXi v_indices;
};

}  // namespace roboplan
