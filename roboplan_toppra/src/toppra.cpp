#include <chrono>
#include <cmath>
#include <numbers>
#include <stdexcept>

#include <pinocchio/spatial/explog.hpp>
#include <toppra/constraint/linear_joint_acceleration.hpp>
#include <toppra/constraint/linear_joint_velocity.hpp>
#include <toppra/parametrizer/const_accel.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan/core/scene_context.hpp>
#include <roboplan/core/scene_utils.hpp>
#include <roboplan_toppra/linear_blend_path.hpp>
#include <roboplan_toppra/toppra.hpp>

namespace {
/// @brief Configuration-space step size for resampling edges with planar joints for spline fitting.
/// @details This is necessary to ensure that the spline fitting doesn't produce large deviations
/// from the original path that could lead to collisions, since the cubic spline treats (x, y,
/// theta) as independent Euclidean scalars and produces a straight-line motion in (x, y) instead of
/// the SE(2) screw motion that the planner used for collision checking.
/// TODO: Make this configurable if needed.
constexpr double kPlanarResampleStep = 0.5;

/// @brief Presents a path's planar joint derivatives in each joint's body frame.
/// @details TOPP-RA limits and reports the derivatives of the path coordinates, which for a planar
/// joint are world-frame (x, y, theta) rates, but Pinocchio and the scene's limits express planar
/// velocities in the joint's body frame. With p = (x, y) and R the heading's rotation, the body
/// velocity is R^T p_s sd and its derivative R^T p_s sdd + R^T (p_ss - theta_s S p_s) sd^2, where S
/// is a quarter turn. Both stay linear in TOPP-RA's path variables, so wrapping the path is enough.
class PlanarBodyFramePath : public toppra::GeometricPath {
public:
  /// @brief Constructor.
  /// @param path The path in collapsed joint coordinates.
  /// @param planar_q_indices The index of each planar joint's x coordinate in the path.
  PlanarBodyFramePath(toppra::GeometricPathPtr path, const std::vector<size_t>& planar_q_indices)
      : toppra::GeometricPath(path->configSize(), path->dof()), path_{std::move(path)},
        planar_q_indices_{planar_q_indices} {}

  /// @brief Evaluates the path, with first and second derivatives in planar joints' body frames.
  toppra::Vector eval_single(toppra::value_type s, int order = 0) const override {
    toppra::Vector value = path_->eval_single(s, order);
    if (order == 0) {
      return value;
    }
    const toppra::Vector q = path_->eval_single(s, 0);
    const toppra::Vector q_s = order == 1 ? value : path_->eval_single(s, 1);
    for (const auto idx : planar_q_indices_) {
      Eigen::Vector2d p = value.segment<2>(idx);
      if (order == 2) {
        p -= q_s(idx + 2) * Eigen::Vector2d(-q_s(idx + 1), q_s(idx));
      }
      value.segment<2>(idx) = Eigen::Rotation2Dd(q(idx + 2)).inverse() * p;
    }
    return value;
  }

  toppra::Bound pathInterval() const override { return path_->pathInterval(); }

private:
  toppra::GeometricPathPtr path_;
  std::vector<size_t> planar_q_indices_;
};

/// @brief Presents a path's floating joint derivatives in each joint's body frame.
/// @details The path coordinates of a floating joint are a world position p and a rotation vector
/// r. With R = exp(r) and J the right Jacobian of exp, the body velocity is (R^T p_s, J r_s) sd.
class FloatingBodyFramePath : public toppra::GeometricPath {
public:
  /// @brief Constructor.
  /// @param path The path in collapsed joint coordinates.
  /// @param floating_q_indices The index of each floating joint's x coordinate in the path.
  FloatingBodyFramePath(toppra::GeometricPathPtr path,
                        const std::vector<size_t>& floating_q_indices)
      : toppra::GeometricPath(path->configSize(), path->dof()), path_{std::move(path)},
        floating_q_indices_{floating_q_indices} {}

  toppra::Vector eval_single(toppra::value_type s, int order = 0) const override {
    toppra::Vector value = path_->eval_single(s, order);
    if (order == 0) {
      return value;
    }
    const toppra::Vector q = path_->eval_single(s, 0);
    const toppra::Vector q_s = order == 1 ? value : path_->eval_single(s, 1);
    for (const auto idx : floating_q_indices_) {
      const Eigen::Vector3d r = q.segment<3>(idx + 3);
      const Eigen::Vector3d r_s = q_s.segment<3>(idx + 3);
      const Eigen::Matrix3d R = pinocchio::exp3(r);
      Eigen::Matrix3d J;
      pinocchio::Jexp3(r, J);
      const Eigen::Vector3d linear = R.transpose() * q_s.segment<3>(idx);
      const Eigen::Vector3d angular = J * r_s;
      if (order == 1) {
        value.segment<3>(idx) = linear;
        value.segment<3>(idx + 3) = angular;
      } else {
        // The right Jacobian's derivative along the path, by central differences.
        constexpr double h = 1.0e-6;
        Eigen::Matrix3d J_plus, J_minus;
        pinocchio::Jexp3(r + h * r_s, J_plus);
        pinocchio::Jexp3(r - h * r_s, J_minus);
        value.segment<3>(idx) = R.transpose() * value.segment<3>(idx) - angular.cross(linear);
        value.segment<3>(idx + 3) =
            J * value.segment<3>(idx + 3) + (J_plus - J_minus) / (2.0 * h) * r_s;
      }
    }
    return value;
  }

  toppra::Bound pathInterval() const override { return path_->pathInterval(); }

private:
  toppra::GeometricPathPtr path_;
  std::vector<size_t> floating_q_indices_;
};
}  // namespace

namespace roboplan {

PathParameterizerTOPPRA::PathParameterizerTOPPRA(const std::shared_ptr<Scene> scene,
                                                 const std::string& group_name)
    : scene_{scene}, group_name_{group_name} {
  // Extract joint velocity + acceleration limits from the scene.
  const auto maybe_joint_velocity_limits = scene_->getVelocityLimitVectors(group_name_);
  if (!maybe_joint_velocity_limits) {
    throw std::runtime_error("Could not initialize TOPP-RA path parameterizer: " +
                             maybe_joint_velocity_limits.error());
  }
  vel_lower_limits_ = maybe_joint_velocity_limits->first;
  vel_upper_limits_ = maybe_joint_velocity_limits->second;
  if ((vel_upper_limits_.array() <= 0.0).any()) {
    throw std::runtime_error("All joint velocity limits in group '" + group_name_ +
                             "' must be positive.");
  }

  const auto maybe_joint_acceleration_limits = scene_->getAccelerationLimitVectors(group_name_);
  if (!maybe_joint_acceleration_limits) {
    throw std::runtime_error("Could not initialize TOPP-RA path parameterizer: " +
                             maybe_joint_acceleration_limits.error());
  }
  acc_lower_limits_ = maybe_joint_acceleration_limits->first;
  acc_upper_limits_ = maybe_joint_acceleration_limits->second;
  if ((acc_upper_limits_.array() <= 0.0).any()) {
    throw std::runtime_error("All joint acceleration limits in group '" + group_name_ +
                             "' must be positive.");
  }

  // Get the continuous joint position indices for unwrapping positions.
  const auto maybe_joint_group_info = scene_->getJointGroupInfo(group_name_);
  if (!maybe_joint_group_info) {
    throw std::runtime_error("Could not initialize TOPP-RA path parameterizer: " +
                             maybe_joint_group_info.error());
  }
  const auto& joint_group_info = maybe_joint_group_info.value();
  joint_names_ = joint_group_info.joint_names;
  q_indices_ = joint_group_info.q_indices;

  auto q_idx = 0;
  for (const auto& joint_name : joint_group_info.joint_names) {
    const auto maybe_joint_info = scene_->getJointInfo(joint_name);
    if (!maybe_joint_info) {
      throw std::runtime_error("Failed to instantiate TOPP-RA: " + maybe_joint_info.error());
    }
    if (maybe_joint_info->type == JointType::CONTINUOUS) {
      continuous_q_indices_.push_back(q_idx);
      q_idx += 1;  // increment by collapsed indices
    } else if (maybe_joint_info->type == JointType::PLANAR) {
      continuous_q_indices_.push_back(q_idx + 2);
      planar_q_indices_.push_back(q_idx);
      q_idx += 3;  // increment by collapsed indices
    } else if (maybe_joint_info->type == JointType::FLOATING) {
      floating_q_indices_.push_back(q_idx);
      q_idx += 6;  // increment by collapsed indices
    } else {
      q_idx += maybe_joint_info->num_position_dofs;
    }
  }
}

tl::expected<toppra::Vectors, std::string>
PathParameterizerTOPPRA::getPathPositionVectors(const JointPath& path,
                                                const Eigen::VectorXd& q_base) {
  // If the joint group contains any planar or floating joints, densely resample each edge using
  // the scene's Lie group interpolation. Otherwise the cubic spline would treat (x, y, theta) as
  // independent Euclidean scalars and produce a straight-line motion in (x, y), which diverges
  // from the screw motion that the planner used for collision checking.
  const bool resample = !planar_q_indices_.empty() || !floating_q_indices_.empty();
  std::vector<Eigen::VectorXd> resampled_positions;
  if (resample) {
    resampled_positions.reserve(path.positions.size());
    resampled_positions.push_back(path.positions.front());
    for (size_t idx = 1; idx < path.positions.size(); ++idx) {
      const auto q_start_full =
          scene_->toFullJointPositions(group_name_, path.positions.at(idx - 1), q_base);
      const auto q_end_full =
          scene_->toFullJointPositions(group_name_, path.positions.at(idx), q_base);
      const auto distance = scene_->configurationDistance(q_start_full, q_end_full);
      const auto num_steps =
          std::max<size_t>(1, static_cast<size_t>(std::ceil(distance / kPlanarResampleStep)));
      for (size_t step = 1; step < num_steps; ++step) {
        const double fraction = static_cast<double>(step) / static_cast<double>(num_steps);
        const auto q_interp_full = scene_->interpolate(q_start_full, q_end_full, fraction);
        resampled_positions.push_back(q_interp_full(q_indices_).eval());
      }
      resampled_positions.push_back(path.positions.at(idx));
    }
  }
  const auto& positions = resample ? resampled_positions : path.positions;

  toppra::Vectors path_pos_vecs;
  path_pos_vecs.reserve(positions.size());
  for (size_t idx = 0; idx < positions.size(); ++idx) {
    const auto& pos = positions.at(idx);
    auto maybe_collapsed_pos = collapseContinuousJointPositions(*scene_, group_name_, pos);
    if (!maybe_collapsed_pos) {
      return tl::make_unexpected(maybe_collapsed_pos.error());
    }
    auto curr_collapsed = maybe_collapsed_pos.value();

    // For continuous joints, take "the short way around" in the spline: if the distance to the
    // previous point is greater than PI, add or subtract 2*PI so we don't travel further than
    // needed.
    if (idx > 0) {
      const auto& prev_collapsed = path_pos_vecs.at(idx - 1);
      for (auto q_idx : continuous_q_indices_) {
        const auto diff = curr_collapsed(q_idx) - prev_collapsed(q_idx);
        if (diff > std::numbers::pi) {
          curr_collapsed(q_idx) -= 2.0 * std::numbers::pi;
        } else if (diff < -std::numbers::pi) {
          curr_collapsed(q_idx) += 2.0 * std::numbers::pi;
        }
      }
      // Likewise, pick the rotation vector closest to the previous one.
      for (auto q_idx : floating_q_indices_) {
        const Eigen::Vector3d rotvec = curr_collapsed.segment<3>(q_idx + 3);
        const Eigen::Vector3d prev = prev_collapsed.segment<3>(q_idx + 3);
        const double angle = rotvec.norm();
        const Eigen::Vector3d axis =
            angle > 1.0e-9 ? Eigen::Vector3d(rotvec / angle) : Eigen::Vector3d(prev.normalized());
        const double turns = std::round((prev.dot(axis) - angle) / (2.0 * std::numbers::pi));
        curr_collapsed.segment<3>(q_idx + 3) = (angle + 2.0 * std::numbers::pi * turns) * axis;
      }
    }
    path_pos_vecs.push_back(curr_collapsed);
  }
  return path_pos_vecs;
}

std::shared_ptr<toppra::PiecewisePolyPath>
PathParameterizerTOPPRA::generateCubicSpline(const toppra::Vectors& path_pos_vecs) {
  const auto num_pts = path_pos_vecs.size();
  Eigen::VectorXd times(num_pts);
  double s = 0.0;
  for (size_t idx = 0; idx < num_pts; ++idx) {
    times(idx) = s;
    s += 1.0;
  }

  // Natural boundary conditions: order 2 is the second derivative, set to zero at both endpoints.
  toppra::BoundaryCond bc{2, Eigen::VectorXd::Zero(path_pos_vecs.at(0).size())};
  toppra::BoundaryCondFull bc_full{{bc, bc}};

  const auto spline = toppra::PiecewisePolyPath::CubicSpline(path_pos_vecs, times, bc_full);
  return std::make_shared<toppra::PiecewisePolyPath>(spline);
}

std::shared_ptr<toppra::PiecewisePolyPath>
PathParameterizerTOPPRA::generateCubicHermiteSpline(const toppra::Vectors& path_pos_vecs) {
  const auto num_pts = path_pos_vecs.size();
  toppra::Vectors path_vel_vecs;
  path_vel_vecs.reserve(num_pts);
  std::vector<double> steps;
  steps.reserve(num_pts);
  double s = 0.0;
  for (size_t idx = 0; idx < num_pts; ++idx) {
    path_vel_vecs.push_back(Eigen::VectorXd::Zero(path_pos_vecs.at(0).size()));
    steps.push_back(s);
    s += 1.0;
  }
  const auto spline =
      toppra::PiecewisePolyPath::CubicHermiteSpline(path_pos_vecs, path_vel_vecs, steps);
  return std::make_shared<toppra::PiecewisePolyPath>(spline);
}

tl::expected<JointTrajectory, std::string>
PathParameterizerTOPPRA::generate(const JointPath& path, const TOPPRAOptions& options,
                                  const std::optional<Eigen::VectorXd>& q_reference) {
  if (q_reference) {
    if (const auto valid = scene_->validateReferencePositions(*q_reference); !valid) {
      return tl::make_unexpected("Bad reference configuration: " + valid.error());
    }
  }
  if (path.positions.size() < 2) {
    return tl::make_unexpected("Path must have at least 2 points.");
  }
  if ((joint_names_.size() != path.joint_names.size()) ||
      !std::equal(joint_names_.begin(), joint_names_.end(), path.joint_names.begin())) {
    return tl::make_unexpected("Path joint names do not match the scene joint names.");
  }
  if (options.dt <= 0.0) {
    return tl::make_unexpected("dt must be strictly positive.");
  }
  if ((options.velocity_scale <= 0.0) || (options.velocity_scale > 1.0)) {
    return tl::make_unexpected(
        "Velocity scale must be greater than 0.0 and less than or equal to 1.0.");
  }
  if ((options.acceleration_scale <= 0.0) || (options.acceleration_scale > 1.0)) {
    return tl::make_unexpected(
        "Acceleration scale must be greater than 0.0 and less than or equal to 1.0.");
  }

  // Create scaled velocity and acceleration constraints.
  toppra::LinearConstraintPtr vel_constraint, acc_constraint;
  vel_constraint = std::make_shared<toppra::constraint::LinearJointVelocity>(
      vel_lower_limits_ * options.velocity_scale, vel_upper_limits_ * options.velocity_scale);
  acc_constraint = std::make_shared<toppra::constraint::LinearJointAcceleration>(
      acc_lower_limits_ * options.acceleration_scale,
      acc_upper_limits_ * options.acceleration_scale);
  toppra::LinearConstraintPtrs constraints = {vel_constraint, acc_constraint};

  // Snapshot the scene into a private context. The joints outside the group stay at q_reference,
  // if given, else at the scene's current positions.
  SceneContext scene_context(*scene_);
  if (q_reference) {
    scene_context.setJointPositions(*q_reference);
  }

  auto maybe_path_pos_vecs = getPathPositionVectors(path, scene_context.getJointPositions());
  if (!maybe_path_pos_vecs) {
    return tl::make_unexpected("Failed to extract position vectors from path: " +
                               maybe_path_pos_vecs.error());
  }
  auto path_pos_vecs = maybe_path_pos_vecs.value();

  // Parse the spline fitting mode and set the collision-check options accordingly.
  // The basic rules are:
  // - If Hermite mode is enabled, we don't need to iterate or check collisions.
  // - If cubic or linear blend mode is enabled, we just do one iteration with collision checking.
  // - If adaptive mode is enabled, we do need to iterate by checking collisions.
  int max_collision_iterations = 0;
  bool using_blend_path = false;
  switch (options.mode) {
  case SplineFittingMode::Hermite:
    max_collision_iterations = 0;
    break;
  case SplineFittingMode::Cubic:
    max_collision_iterations = 1;
    break;
  case SplineFittingMode::LinearBlend:
    max_collision_iterations = 1;
    using_blend_path = true;
    break;
  case SplineFittingMode::Adaptive:
    max_collision_iterations = options.max_adaptive_iterations;
    break;
  }

  // Inserting waypoints cannot fix colliding endpoints, so skip straight to the fallback.
  if (max_collision_iterations > 0) {
    const auto q_start = scene_context.toFullJointPositions(group_name_, path.positions.front());
    const auto q_end = scene_context.toFullJointPositions(group_name_, path.positions.back());
    if (scene_context.hasCollisions(q_start) || scene_context.hasCollisions(q_end)) {
      max_collision_iterations = 0;
    }
  }

  toppra::GeometricPathPtr geom_path;
  bool found_collision_free_path = false;
  for (int idx = 0; idx < max_collision_iterations; ++idx) {
    // Create the geometric path for this iteration.
    if (using_blend_path) {
      geom_path = std::make_shared<LinearBlendPath>(path_pos_vecs, options.max_blend_deviation);
    } else {
      geom_path = generateCubicSpline(path_pos_vecs);
    }

    // Collision check the geometric path.
    // This assumes the initial path has time indices for each point at exactly increments of
    // 1.0 (which is the case). These time values will later be modified by the final TOPP-RA
    // algorithm.
    int last_collision_index = -1;
    size_t points_added = 0;
    const auto time_points = geom_path->proposeGridpoints(
        /* max_segment_error */ 1.0e-4, /* max_iteration */ 100, options.max_adaptive_step_size);
    for (const auto t : time_points) {
      // If the current point has already been added, can skip to the next time point.
      const auto t_idx = static_cast<int>(t);
      if (last_collision_index == t_idx) {
        continue;
      }

      const auto q = geom_path->eval_single(t, 0);
      const auto maybe_q_expanded = expandContinuousJointPositions(*scene_, group_name_, q);
      if (!maybe_q_expanded) {
        return tl::make_unexpected("Failed to collision check geometric path: " +
                                   maybe_q_expanded.error());
      }
      const auto q_full = scene_context.toFullJointPositions(group_name_, maybe_q_expanded.value());

      // If a collision is found, add a waypoint in the middle of the current and next point.
      // Don't add points in the final iteration, as it is not needed.
      if (scene_context.hasCollisions(q_full)) {
        last_collision_index = t_idx;
        if (idx < max_collision_iterations - 1) {
          const auto& q_prev = path_pos_vecs.at(t_idx + points_added);
          const auto& q_next = path_pos_vecs.at(t_idx + points_added + 1);
          const auto q_interp = 0.5 * (q_prev + q_next);
          path_pos_vecs.insert(path_pos_vecs.begin() + t_idx + points_added + 1, q_interp);
          ++points_added;
        }
      }
    }

    if (last_collision_index == -1) {
      found_collision_free_path = true;
      break;
    }
  }

  // If necessary, fall back to a Hermite cubic spline using the original path. This happens with
  // Hermite mode or if we didn't find a collision-free path with the other modes. Clear the blend
  // path flag so the gridpoint seeding below does not reuse a colliding linear blend path.
  if (!found_collision_free_path) {
    geom_path = generateCubicHermiteSpline(
        getPathPositionVectors(path, scene_context.getJointPositions()).value());
    using_blend_path = false;
  }

  // The algorithm's default uniform grid misses the curvature peaks at the LinearBlend path's
  // line<->arc junctions and the spline knots, letting the acceleration constraint be violated
  // between gridpoints. Seed a curvature-adaptive grid that lands on every segment boundary, so
  // the acceleration at each one is enforced. The splines put a knot at every integer parameter.
  toppra::Vector initial_gridpoints;
  if (using_blend_path) {
    initial_gridpoints = std::static_pointer_cast<LinearBlendPath>(geom_path)->segmentBoundaries();
  } else {
    const auto num_knots = static_cast<Eigen::Index>(std::round(geom_path->pathInterval()[1])) + 1;
    initial_gridpoints = toppra::Vector::LinSpaced(num_knots, 0.0, num_knots - 1.0);
  }
  const auto gridpoints = geom_path->proposeGridpoints(
      /* max_segment_error */ 1.0e-5, /* max_iteration */ 100, /* max_segment_length */ 0.02,
      /* min_num_points */ 100, initial_gridpoints);

  // Solve TOPP-RA problem, limiting and reporting planar and floating joints in their body frames.
  if (!planar_q_indices_.empty()) {
    geom_path = std::make_shared<PlanarBodyFramePath>(geom_path, planar_q_indices_);
  }
  if (!floating_q_indices_.empty()) {
    geom_path = std::make_shared<FloatingBodyFramePath>(geom_path, floating_q_indices_);
  }
  acc_constraint->discretizationType(toppra::DiscretizationType::Interpolation);
  toppra::PathParametrizationAlgorithmPtr algo =
      std::make_shared<toppra::algorithm::TOPPRA>(constraints, geom_path);
  algo->setGridpoints(gridpoints);
  auto rc = algo->computePathParametrization();

  // Interpolation can fail the forward pass numerically where the profile rides the acceleration
  // limit along a blend arc. Collocation avoids that but enforces the limit more loosely, so it is
  // only a fallback.
  if (rc != toppra::ReturnCode::OK && using_blend_path) {
    acc_constraint->discretizationType(toppra::DiscretizationType::Collocation);
    algo = std::make_shared<toppra::algorithm::TOPPRA>(constraints, geom_path);
    algo->setGridpoints(gridpoints);
    rc = algo->computePathParametrization();
  }
  if (rc != toppra::ReturnCode::OK) {
    return tl::make_unexpected("TOPPRA failed with return code " +
                               std::to_string(static_cast<int>(rc)));
  }

  // Evaluate the parameterized path at the specified times.
  const auto param_data = algo->getParameterizationData();
  const auto const_acc = std::make_shared<toppra::parametrizer::ConstAccel>(
      geom_path, param_data.gridpoints, param_data.parametrization);

  JointTrajectory traj;
  traj.joint_names = path.joint_names;

  const auto t_final = const_acc->pathInterval()[1];
  const auto num_traj_pts = static_cast<size_t>(std::ceil(t_final / options.dt)) + 1;
  traj.times.reserve(num_traj_pts);
  traj.positions.reserve(num_traj_pts);
  traj.velocities.reserve(num_traj_pts);
  traj.accelerations.reserve(num_traj_pts);
  for (size_t i = 0; i < num_traj_pts; ++i) {
    const auto t = std::min(static_cast<double>(i) * options.dt, t_final);
    traj.times.push_back(t);
  }
  Eigen::Map<Eigen::VectorXd> times_vec(traj.times.data(), traj.times.size());
  for (const auto& pos : const_acc->eval(times_vec, 0)) {
    const auto maybe_expanded_pos = expandContinuousJointPositions(*scene_, group_name_, pos);
    if (!maybe_expanded_pos) {
      return tl::make_unexpected("Failed to compute path parameterization: " +
                                 maybe_expanded_pos.error());
    }
    traj.positions.push_back(maybe_expanded_pos.value());
  }
  for (const auto& vel : const_acc->eval(times_vec, 1)) {
    traj.velocities.push_back(vel);
  }
  for (const auto& acc : const_acc->eval(times_vec, 2)) {
    traj.accelerations.push_back(acc);
  }

  return traj;
}

}  // namespace roboplan
