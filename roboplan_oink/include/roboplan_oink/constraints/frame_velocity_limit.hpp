#pragma once

#include <optional>
#include <string>

#include <Eigen/Dense>
#include <roboplan_oink/optimal_ik.hpp>

namespace roboplan {

/// @brief Cartesian velocity limit constraint on a frame (e.g., a tool frame).
///
/// The Cartesian counterpart of VelocityLimit: bounds the spatial velocity (twist) of a frame
/// rather than the joint velocities. With J the frame Jacobian of the joint group, expressed in
/// LOCAL_WORLD_ALIGNED (linear velocity of the frame origin and angular velocity, both along
/// the world axes), the twist over one step is J*Δq/dt, so the constraint is
///     -dt*v_max <= J*Δq <= dt*v_max
/// with one row per twist component [vx, vy, vz, wx, wy, wz].
///
/// With a base frame, the limit applies to the frame's twist relative to that base (for example
/// a tool relative to a mobile base), and the six components are along the base frame's axes:
/// the rows are R_base^T * J_rel, with J_rel the relative frame Jacobian of
/// Scene::computeRelativeFrameJacobian. Joint motion that moves the frame and the base together
/// is then free. Without a base frame (the default), the twist is relative to the universe
/// frame, along the world axes, as in Scene::forwardKinematics.
///
/// The bound is per axis, so the speed along a diagonal can reach sqrt(3) times the per-axis
/// value. Use an infinite entry to leave an axis unconstrained.
struct FrameVelocityLimit : public Constraints {
  /// @brief Constructor.
  /// @param oink The Oink solver this constraint will be used with (provides v_indices).
  /// @param scene The scene used to resolve the frame ID and allocate storage.
  /// @param frame_name Name of the constrained frame.
  /// @param dt Control timestep (seconds).
  /// @param v_max Maximum twist [vx, vy, vz, wx, wy, wz] (m/s and rad/s), along the base frame's
  ///        axes (world axes by default). Entries must be non-negative; use infinity to leave an
  ///        axis unconstrained.
  /// @param base_frame Optional base frame the twist is measured against. If empty, the
  ///        universe (world) frame.
  /// @throws std::runtime_error if the frame or the base frame is not found in the scene.
  /// @throws std::invalid_argument if dt <= 0 or any entry of v_max is negative.
  FrameVelocityLimit(const Oink& oink, const Scene& scene, const std::string& frame_name, double dt,
                     const Eigen::Matrix<double, 6, 1>& v_max, const std::string& base_frame = "");

  /// @brief Returns 6 (3 linear + 3 angular rows).
  int getNumConstraints(const SceneContext& context) const override;

  /// @brief Compute QP constraint matrices for the frame velocity limit.
  /// @param context The context supplying the configuration and the kinematics scratch.
  /// @param constraint_matrix Output constraint matrix J (6 × num_variables).
  /// @param lower_bounds Output lower bounds vector (6).
  /// @param upper_bounds Output upper bounds vector (6).
  /// @return void on success, error message on failure.
  tl::expected<void, std::string>
  computeQpConstraints(const SceneContext& context, Eigen::Ref<Eigen::MatrixXd> constraint_matrix,
                       Eigen::Ref<Eigen::VectorXd> lower_bounds,
                       Eigen::Ref<Eigen::VectorXd> upper_bounds) const override;

  std::string frame_name;          ///< Name of the constrained frame.
  pinocchio::FrameIndex frame_id;  ///< Index of the constrained frame.
  std::string base_frame;          ///< Base frame name, or empty for the universe frame.
  std::optional<pinocchio::FrameIndex> base_frame_id;  ///< Index of the base frame, if set.
  double dt;                                           ///< Control timestep (seconds).
  Eigen::Matrix<double, 6, 1> v_max;  ///< Maximum twist, along the base frame's (or world) axes.
  Eigen::VectorXi v_indices;          ///< Velocity indices of the joint group.
  mutable Eigen::MatrixXd full_jacobian;  ///< Pre-allocated full-robot Jacobian (6 x model.nv).
};

}  // namespace roboplan
