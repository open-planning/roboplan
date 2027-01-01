#include <roboplan_oink/constraints/support_polygon.hpp>

#include <limits>
#include <stdexcept>

#include <pinocchio/algorithm/center-of-mass.hpp>

#include <roboplan/core/constraints.hpp>

namespace roboplan {

SupportPolygonConstraint::SupportPolygonConstraint(const Oink& oink,
                                                   const Eigen::MatrixX2d& contact_points,
                                                   double margin, double gain)
    : gain(gain), v_indices(oink.v_indices) {
  if (gain <= 0.0 || gain > 1.0) {
    throw std::invalid_argument("SupportPolygonConstraint: gain must be in (0, 1]");
  }
  std::tie(A, b) = computeSupportPolygon(contact_points, margin);
}

int SupportPolygonConstraint::getNumConstraints(const SceneContext& /*context*/) const {
  return b.size();
}

Eigen::VectorXd SupportPolygonConstraint::computeViolation(const SceneContext& context) const {
  const Eigen::Vector3d& com = pinocchio::centerOfMass(context.getModel(), context.getData(),
                                                       context.getJointPositions(), false);
  return (A * com.head<2>() - b).cwiseMax(0.0);
}

tl::expected<void, std::string> SupportPolygonConstraint::computeQpConstraints(
    const SceneContext& context, Eigen::Ref<Eigen::MatrixXd> constraint_matrix,
    Eigen::Ref<Eigen::VectorXd> lower_bounds, Eigen::Ref<Eigen::VectorXd> upper_bounds) const {
  const auto& jacobian = pinocchio::jacobianCenterOfMass(context.getModel(), context.getData(),
                                                         context.getJointPositions());
  constraint_matrix = A * jacobian.topRows<2>()(Eigen::placeholders::all, v_indices);
  const Eigen::VectorXd slack = b - A * context.getData().com[0].head<2>();
  lower_bounds.setConstant(-std::numeric_limits<double>::infinity());
  upper_bounds = (slack.array() < 0.0).select(gain * slack, slack);
  return {};
}

}  // namespace roboplan
