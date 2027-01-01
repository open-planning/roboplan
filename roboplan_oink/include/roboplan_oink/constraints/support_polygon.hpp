#pragma once

#include <Eigen/Dense>
#include <roboplan_oink/optimal_ik.hpp>

namespace roboplan {

/// @brief Hard constraint that keeps the center of mass over a support polygon on flat ground.
///
/// With the polygon as half-planes A * com_xy <= b (see computeSupportPolygon()), each step is
/// bounded by the distance left to every edge:
///     A J_com δq <= b - A com_xy
///
/// Outside the polygon, each step must remove at least a fraction `gain` of the excess.
struct SupportPolygonConstraint : public Constraints {
  /// @brief Constructor.
  /// @param oink The Oink solver this constraint will be used with (provides v_indices).
  /// @param contact_points The world-frame xy positions of the contact points, one per row.
  /// @param margin The distance, in meters, to shrink the polygon inward by.
  /// @param gain Fraction of the excess to remove per step (0 < gain <= 1).
  SupportPolygonConstraint(const Oink& oink, const Eigen::MatrixX2d& contact_points,
                           double margin = 0.0, double gain = 1.0);

  /// @brief Returns the number of polygon edges.
  int getNumConstraints(const SceneContext& context) const override;

  tl::expected<void, std::string>
  computeQpConstraints(const SceneContext& context, Eigen::Ref<Eigen::MatrixXd> constraint_matrix,
                       Eigen::Ref<Eigen::VectorXd> lower_bounds,
                       Eigen::Ref<Eigen::VectorXd> upper_bounds) const override;

  /// @brief How far the center of mass is outside each edge, zero for the edges it is inside.
  Eigen::VectorXd computeViolation(const SceneContext& context) const override;

  /// @brief The polygon half-planes A * com_xy <= b.
  Eigen::MatrixX2d A;
  Eigen::VectorXd b;
  double gain;
  Eigen::VectorXi v_indices;
};

}  // namespace roboplan
