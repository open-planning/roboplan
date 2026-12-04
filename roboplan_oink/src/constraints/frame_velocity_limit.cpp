#include <roboplan_oink/constraints/frame_velocity_limit.hpp>

#include <stdexcept>

namespace roboplan {

FrameVelocityLimit::FrameVelocityLimit(const Oink& oink, const Scene& scene,
                                       const std::string& frame_name, double dt,
                                       const Eigen::Matrix<double, 6, 1>& v_max,
                                       const std::string& base_frame)
    : frame_name(frame_name), base_frame(base_frame), dt(dt), v_max(v_max),
      v_indices(oink.v_indices), full_jacobian(Eigen::MatrixXd::Zero(6, scene.getModel().nv)) {
  const auto maybe_frame_id = scene.getFrameId(frame_name);
  if (!maybe_frame_id) {
    throw std::runtime_error("FrameVelocityLimit: " + maybe_frame_id.error());
  }
  frame_id = maybe_frame_id.value();
  if (!base_frame.empty()) {
    const auto maybe_base_frame_id = scene.getFrameId(base_frame);
    if (!maybe_base_frame_id) {
      throw std::runtime_error("FrameVelocityLimit: " + maybe_base_frame_id.error());
    }
    base_frame_id = maybe_base_frame_id.value();
  }
  if (dt <= 0.0) {
    throw std::invalid_argument("FrameVelocityLimit: dt must be positive, got " +
                                std::to_string(dt));
  }
  for (int i = 0; i < 6; ++i) {
    if (!(v_max(i) >= 0.0)) {
      throw std::invalid_argument("FrameVelocityLimit: v_max[" + std::to_string(i) +
                                  "] must be non-negative, got " + std::to_string(v_max(i)));
    }
  }
}

int FrameVelocityLimit::getNumConstraints(const SceneContext& /*context*/) const { return 6; }

tl::expected<void, std::string> FrameVelocityLimit::computeQpConstraints(
    const SceneContext& context, Eigen::Ref<Eigen::MatrixXd> constraint_matrix,
    Eigen::Ref<Eigen::VectorXd> lower_bounds, Eigen::Ref<Eigen::VectorXd> upper_bounds) const {
  const auto num_variables = v_indices.size();
  if (constraint_matrix.rows() != 6 || constraint_matrix.cols() != num_variables) {
    return tl::make_unexpected(
        "FrameVelocityLimit: constraint_matrix size mismatch. Expected (6 x " +
        std::to_string(num_variables) + "), got (" + std::to_string(constraint_matrix.rows()) +
        " x " + std::to_string(constraint_matrix.cols()) + ")");
  }
  if (lower_bounds.size() != 6 || upper_bounds.size() != 6) {
    return tl::make_unexpected("FrameVelocityLimit: bounds size mismatch. Expected 6, got " +
                               std::to_string(lower_bounds.size()) + " and " +
                               std::to_string(upper_bounds.size()));
  }

  // Twist of the frame over one step: J * delta_q / dt, with J the group's columns of the frame
  // Jacobian in world-aligned axes, or of the Jacobian relative to the base frame, rotated into the
  // base frame's axes.
  full_jacobian.setZero();
  if (base_frame_id.has_value()) {
    context.computeRelativeFrameJacobian(context.getJointPositions(), frame_id, base_frame,
                                         pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED,
                                         full_jacobian);
    // The relative Jacobian's linear rows are R_base * d(p_rel)/dt and its angular rows the
    // relative angular velocity, both in world axes (oMf of the base was refreshed by the call).
    const Eigen::Matrix3d R_base_T =
        context.getData().oMf[base_frame_id.value()].rotation().transpose();
    constraint_matrix.topRows<3>() =
        R_base_T * full_jacobian.topRows<3>()(Eigen::placeholders::all, v_indices);
    constraint_matrix.bottomRows<3>() =
        R_base_T * full_jacobian.bottomRows<3>()(Eigen::placeholders::all, v_indices);
  } else {
    context.computeFrameJacobian(context.getJointPositions(), frame_id,
                                 pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, full_jacobian);
    constraint_matrix = full_jacobian(Eigen::placeholders::all, v_indices);
  }

  lower_bounds = -dt * v_max;
  upper_bounds = dt * v_max;
  return {};
}

}  // namespace roboplan
