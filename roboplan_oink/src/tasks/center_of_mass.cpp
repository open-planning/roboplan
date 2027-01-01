#include <roboplan_oink/tasks/center_of_mass.hpp>

#include <pinocchio/algorithm/center-of-mass.hpp>

namespace roboplan {

CenterOfMassTask::CenterOfMassTask(const Oink& oink, const Eigen::Vector3d& target,
                                   const CenterOfMassTaskOptions& options)
    : Task(options.priority, Eigen::MatrixXd(options.cost.cwiseSqrt().asDiagonal()),
           options.task_gain, options.lm_damping),
      target(target), tolerance(options.tolerance), v_indices(oink.v_indices) {
  initializeStorage(3, v_indices.size());
}

tl::expected<void, std::string> CenterOfMassTask::computeJacobian(const SceneContext& context) {
  const auto& jacobian = pinocchio::jacobianCenterOfMass(context.getModel(), context.getData(),
                                                         context.getJointPositions());
  // Negated to match the QP formulation, like FrameTask.
  jacobian_container = -jacobian(Eigen::placeholders::all, v_indices);
  return {};
}

tl::expected<void, std::string> CenterOfMassTask::computeError(const SceneContext& context) {
  // Reads the center of mass that computeJacobian() just placed in the context's data.
  error_container = target - context.getData().com[0];
  return {};
}

double CenterOfMassTask::normalizedError() const {
  return (weight.diagonal().array() > 0.0).select(error_container, 0.0).norm() / tolerance;
}

}  // namespace roboplan
