#include <roboplan_ruckig/ruckig.hpp>

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Geometry>
#include <ruckig/ruckig.hpp>

#include <roboplan/core/scene_context.hpp>
#include <roboplan/core/scene_utils.hpp>

namespace roboplan {

namespace {

/// @brief Threshold above which Scene limits are treated as unset/unlimited sentinels.
/// @details Scene stores unset limits as std::numeric_limits<double>::max() (~1.8e308), which
/// overflows Ruckig's internal arithmetic if passed directly.
constexpr double kMaxFiniteLimit = 1e100;

/// @brief Tolerance for analytical position limit checks, in joint units (rad or m).
constexpr double kPositionLimitTolerance = 1e-6;

/// @brief Tolerance for avoiding duplicate final samples when duration is near a multiple of dt.
constexpr double kTimeEpsilon = 1e-12;

/// @brief Fallback finite velocity limit passed to Ruckig in Velocity mode when unset.
constexpr double kFallbackVelocityLimit = 1.0;

ruckig::ControlInterface toRuckigControlInterface(RuckigControlInterface mode) {
  switch (mode) {
  case RuckigControlInterface::Position:
    return ruckig::ControlInterface::Position;
  case RuckigControlInterface::Velocity:
    return ruckig::ControlInterface::Velocity;
  }
  return ruckig::ControlInterface::Position;
}

ruckig::Synchronization toRuckigSynchronization(RuckigSynchronization sync) {
  switch (sync) {
  case RuckigSynchronization::Time:
    return ruckig::Synchronization::Time;
  case RuckigSynchronization::TimeIfNecessary:
    return ruckig::Synchronization::TimeIfNecessary;
  case RuckigSynchronization::Phase:
    return ruckig::Synchronization::Phase;
  case RuckigSynchronization::None:
    return ruckig::Synchronization::None;
  }
  return ruckig::Synchronization::Time;
}

ruckig::DurationDiscretization
toRuckigDurationDiscretization(RuckigDurationDiscretization discretization) {
  switch (discretization) {
  case RuckigDurationDiscretization::Continuous:
    return ruckig::DurationDiscretization::Continuous;
  case RuckigDurationDiscretization::Discrete:
    return ruckig::DurationDiscretization::Discrete;
  }
  return ruckig::DurationDiscretization::Continuous;
}

std::string ruckigResultToString(ruckig::Result result) {
  switch (result) {
  case ruckig::Result::Working:
    return "Working";
  case ruckig::Result::Finished:
    return "Finished";
  case ruckig::Result::Error:
    return "Ruckig unclassified error";
  case ruckig::Result::ErrorInvalidInput:
    return "Ruckig invalid input parameter (check limits, state bounds, and options)";
  case ruckig::Result::ErrorTrajectoryDuration:
    return "Ruckig trajectory duration exceeds numerical limits";
  case ruckig::Result::ErrorPositionalLimits:
    return "Ruckig trajectory exceeds positional limits";
  case ruckig::Result::ErrorExecutionTimeCalculation:
    return "Ruckig failed during execution time calculation";
  case ruckig::Result::ErrorSynchronizationCalculation:
    return "Ruckig failed during synchronization calculation";
  default:
    return "Ruckig error code " + std::to_string(static_cast<int>(result));
  }
}

tl::expected<void, std::string> validateOverrideVector(const Eigen::VectorXd& vec,
                                                       const char* name) {
  for (Eigen::Index i = 0; i < vec.size(); ++i) {
    const double val = vec[i];
    if (!std::isfinite(val) || val <= 0.0 || val >= kMaxFiniteLimit) {
      return tl::make_unexpected(std::string(name) + " override at index " + std::to_string(i) +
                                 " must be finite and strictly positive (got " +
                                 std::to_string(val) + ").");
    }
  }
  return {};
}

tl::expected<void, std::string> checkVectorMatchesDofs(const std::optional<Eigen::VectorXd>& vec,
                                                       size_t dofs, const char* name) {
  if (vec.has_value() && std::cmp_not_equal(vec->size(), dofs)) {
    return tl::make_unexpected(std::string(name) + " override size (" +
                               std::to_string(vec->size()) + ") does not match group DOFs (" +
                               std::to_string(dofs) + ").");
  }
  return {};
}

void copyEigenToStd(const Eigen::VectorXd& src, std::vector<double>& dst) {
  for (size_t i = 0; i < dst.size(); ++i) {
    dst[i] = src[static_cast<Eigen::Index>(i)];
  }
}

void copyStdToEigen(const std::vector<double>& src, Eigen::VectorXd& dst) {
  for (size_t i = 0; i < src.size(); ++i) {
    dst[static_cast<Eigen::Index>(i)] = src[i];
  }
}

void planarBodyToWorld(const std::vector<size_t>& planar_indices,
                       const Eigen::VectorXd& collapsed_pos, Eigen::VectorXd& vel,
                       Eigen::VectorXd& acc) {
  for (const auto idx_u : planar_indices) {
    const auto idx = static_cast<Eigen::Index>(idx_u);
    const double theta = collapsed_pos[idx + 2];
    const double omega = vel[idx + 2];
    const Eigen::Rotation2Dd rot(theta);
    const Eigen::Vector2d v_w = rot * vel.segment<2>(idx);
    const Eigen::Vector2d a_w =
        rot * acc.segment<2>(idx) + omega * Eigen::Vector2d(-v_w.y(), v_w.x());
    vel.segment<2>(idx) = v_w;
    acc.segment<2>(idx) = a_w;
  }
}

void planarWorldToBody(const std::vector<size_t>& planar_indices,
                       const Eigen::VectorXd& collapsed_pos, Eigen::VectorXd& vel,
                       Eigen::VectorXd& acc) {
  for (const auto idx_u : planar_indices) {
    const auto idx = static_cast<Eigen::Index>(idx_u);
    const double theta = collapsed_pos[idx + 2];
    const double omega = vel[idx + 2];
    const Eigen::Rotation2Dd rot_inv = Eigen::Rotation2Dd(theta).inverse();
    const Eigen::Vector2d v_w = vel.segment<2>(idx);
    vel.segment<2>(idx) = rot_inv * v_w;
    acc.segment<2>(idx) =
        rot_inv * (acc.segment<2>(idx) - omega * Eigen::Vector2d(-v_w.y(), v_w.x()));
  }
}

}  // namespace

struct TrajectoryGeneratorRuckig::Impl {
  explicit Impl(size_t dofs, double dt) : otg(dofs, dt), input(dofs), output(dofs) {
    last_unwrapped_pos.assign(dofs, 0.0);
    last_world_vel.assign(dofs, 0.0);
    last_world_acc.assign(dofs, 0.0);
    collapsed_pos_scratch.resize(static_cast<Eigen::Index>(dofs));
    state_vel_scratch.resize(static_cast<Eigen::Index>(dofs));
    state_acc_scratch.resize(static_cast<Eigen::Index>(dofs));
  }

  ruckig::Ruckig<ruckig::DynamicDOFs> otg;
  ruckig::InputParameter<ruckig::DynamicDOFs> input;
  ruckig::OutputParameter<ruckig::DynamicDOFs> output;

  bool has_last_output{false};
  std::vector<double> last_unwrapped_pos;
  std::vector<double> last_world_vel;
  std::vector<double> last_world_acc;
  Eigen::VectorXd collapsed_pos_scratch;
  Eigen::VectorXd state_vel_scratch;
  Eigen::VectorXd state_acc_scratch;
};

tl::expected<void, std::string> RuckigOptions::validate() const {
  if (!std::isfinite(dt) || dt <= 0.0) {
    return tl::make_unexpected("dt must be finite and strictly positive.");
  }
  if (!std::isfinite(velocity_scale) || velocity_scale <= 0.0 || velocity_scale > 1.0) {
    return tl::make_unexpected("velocity_scale must be in the interval (0, 1].");
  }
  if (!std::isfinite(acceleration_scale) || acceleration_scale <= 0.0 || acceleration_scale > 1.0) {
    return tl::make_unexpected("acceleration_scale must be in the interval (0, 1].");
  }
  if (!std::isfinite(jerk_scale) || jerk_scale <= 0.0 || jerk_scale > 1.0) {
    return tl::make_unexpected("jerk_scale must be in the interval (0, 1].");
  }
  if (minimum_duration.has_value() &&
      (!std::isfinite(*minimum_duration) || *minimum_duration < 0.0)) {
    return tl::make_unexpected("minimum_duration must be finite and non-negative.");
  }
  if (max_velocity.has_value()) {
    if (const auto ok = validateOverrideVector(*max_velocity, "max_velocity"); !ok) {
      return ok;
    }
  }
  if (max_acceleration.has_value()) {
    if (const auto ok = validateOverrideVector(*max_acceleration, "max_acceleration"); !ok) {
      return ok;
    }
  }
  if (max_jerk.has_value()) {
    if (const auto ok = validateOverrideVector(*max_jerk, "max_jerk"); !ok) {
      return ok;
    }
  }
  return {};
}

TrajectoryGeneratorRuckig::TrajectoryGeneratorRuckig(const std::shared_ptr<Scene> scene,
                                                     std::string group_name, RuckigOptions options)
    : scene_{scene}, group_name_{std::move(group_name)}, options_{std::move(options)} {
  if (!scene_) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: scene is null.");
  }
  if (const auto valid = options_.validate(); !valid) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: " + valid.error());
  }

  const auto maybe_group_info = scene_->getJointGroupInfo(group_name_);
  if (!maybe_group_info) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: " +
                             maybe_group_info.error());
  }
  const auto& group_info = maybe_group_info.value();
  q_indices_ = group_info.q_indices;

  size_t dof_idx = 0;
  for (const auto& joint_name : group_info.joint_names) {
    const auto maybe_joint_info = scene_->getJointInfo(joint_name);
    if (!maybe_joint_info) {
      throw std::runtime_error("Could not initialize Ruckig trajectory generator: " +
                               maybe_joint_info.error());
    }
    const auto& joint_info = maybe_joint_info.value();
    if (joint_info.mimic_info.has_value()) {
      continue;
    }

    switch (joint_info.type) {
    case JointType::FLOATING:
      throw std::runtime_error("Floating joints are not supported by TrajectoryGeneratorRuckig.");
    case JointType::PLANAR:
      planar_dof_indices_.push_back(dof_idx);
      continuous_dof_indices_.push_back(dof_idx + 2);
      bounded_dof_mask_.push_back(true);
      bounded_dof_mask_.push_back(true);
      bounded_dof_mask_.push_back(false);
      dof_names_.push_back(joint_name + "[x]");
      dof_names_.push_back(joint_name + "[y]");
      dof_names_.push_back(joint_name + "[theta]");
      break;
    case JointType::CONTINUOUS:
      continuous_dof_indices_.push_back(dof_idx);
      bounded_dof_mask_.push_back(false);
      dof_names_.push_back(joint_name);
      break;
    case JointType::PRISMATIC:
    case JointType::REVOLUTE:
      bounded_dof_mask_.push_back(true);
      dof_names_.push_back(joint_name);
      break;
    default:
      throw std::runtime_error("Unsupported joint type for joint '" + joint_name +
                               "' in TrajectoryGeneratorRuckig.");
    }

    joint_names_.push_back(joint_name);
    dof_idx += joint_info.num_velocity_dofs;
  }

  dofs_ = dof_idx;
  if (dofs_ == 0) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: group '" +
                             group_name_ + "' has no actuated degrees of freedom.");
  }
  if (const auto sizes_ok = validateOptionSizes(options_); !sizes_ok) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: " +
                             sizes_ok.error());
  }

  const auto maybe_pos_limits = scene_->getPositionLimitVectors(group_name_, /*collapsed=*/true);
  if (!maybe_pos_limits) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: " +
                             maybe_pos_limits.error());
  }
  pos_lower_ = maybe_pos_limits->first;
  pos_upper_ = maybe_pos_limits->second;

  const auto maybe_vel_limits = scene_->getVelocityLimitVectors(group_name_);
  if (!maybe_vel_limits) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: " +
                             maybe_vel_limits.error());
  }
  vel_limit_ = maybe_vel_limits->second;

  const auto maybe_acc_limits = scene_->getAccelerationLimitVectors(group_name_);
  if (!maybe_acc_limits) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: " +
                             maybe_acc_limits.error());
  }
  acc_limit_ = maybe_acc_limits->second;

  const auto maybe_jerk_limits = scene_->getJerkLimitVectors(group_name_);
  if (!maybe_jerk_limits) {
    throw std::runtime_error("Could not initialize Ruckig trajectory generator: " +
                             maybe_jerk_limits.error());
  }
  jerk_limit_ = maybe_jerk_limits->second;

  impl_ = std::make_unique<Impl>(dofs_, options_.dt);
}

TrajectoryGeneratorRuckig::~TrajectoryGeneratorRuckig() = default;

tl::expected<void, std::string>
TrajectoryGeneratorRuckig::validateOptionSizes(const RuckigOptions& options) const {
  if (const auto ok = checkVectorMatchesDofs(options.max_velocity, dofs_, "max_velocity"); !ok) {
    return ok;
  }
  if (const auto ok = checkVectorMatchesDofs(options.max_acceleration, dofs_, "max_acceleration");
      !ok) {
    return ok;
  }
  if (const auto ok = checkVectorMatchesDofs(options.max_jerk, dofs_, "max_jerk"); !ok) {
    return ok;
  }
  return {};
}

tl::expected<void, std::string>
TrajectoryGeneratorRuckig::setOptions(const RuckigOptions& options) {
  if (const auto valid = options.validate(); !valid) {
    return valid;
  }
  if (const auto sizes_ok = validateOptionSizes(options); !sizes_ok) {
    return sizes_ok;
  }
  options_ = options;
  impl_->otg.delta_time = options_.dt;
  reset();
  return {};
}

const RuckigOptions& TrajectoryGeneratorRuckig::getOptions() const { return options_; }

void TrajectoryGeneratorRuckig::reset() {
  impl_->otg.reset();
  impl_->has_last_output = false;
  std::fill(impl_->last_unwrapped_pos.begin(), impl_->last_unwrapped_pos.end(), 0.0);
  std::fill(impl_->last_world_vel.begin(), impl_->last_world_vel.end(), 0.0);
  std::fill(impl_->last_world_acc.begin(), impl_->last_world_acc.end(), 0.0);
}

const std::vector<std::string>& TrajectoryGeneratorRuckig::getJointNames() const {
  return joint_names_;
}

size_t TrajectoryGeneratorRuckig::getDofs() const { return dofs_; }

tl::expected<void, std::string> TrajectoryGeneratorRuckig::resolveEffectiveLimits(
    const RuckigOptions& options, std::vector<double>& max_vel, std::vector<double>& max_acc,
    std::vector<double>& max_jerk) const {
  if (const auto sizes_ok = validateOptionSizes(options); !sizes_ok) {
    return sizes_ok;
  }

  const bool is_position_mode = options.control_interface == RuckigControlInterface::Position;
  max_vel.resize(dofs_);
  max_acc.resize(dofs_);
  max_jerk.resize(dofs_);

  for (size_t i = 0; i < dofs_; ++i) {
    const auto idx = static_cast<Eigen::Index>(i);
    const double raw_vel =
        options.max_velocity.has_value() ? (*options.max_velocity)[idx] : vel_limit_[idx];
    if (is_position_mode) {
      if (!std::isfinite(raw_vel) || raw_vel <= 0.0 || raw_vel >= kMaxFiniteLimit) {
        return tl::make_unexpected(
            "Joint '" + dof_names_[i] +
            "' has an invalid or unlimited velocity limit. Set limits via "
            "Scene::importJointLimitsFromConfig() or RuckigOptions::max_velocity.");
      }
      max_vel[i] = raw_vel * options.velocity_scale;
    } else {
      const bool valid_vel = std::isfinite(raw_vel) && raw_vel > 0.0 && raw_vel < kMaxFiniteLimit;
      max_vel[i] = valid_vel ? raw_vel * options.velocity_scale : kFallbackVelocityLimit;
    }

    const double raw_acc =
        options.max_acceleration.has_value() ? (*options.max_acceleration)[idx] : acc_limit_[idx];
    if (!std::isfinite(raw_acc) || raw_acc <= 0.0 || raw_acc >= kMaxFiniteLimit) {
      return tl::make_unexpected(
          "Joint '" + dof_names_[i] +
          "' has an invalid or unlimited acceleration limit. Set limits via "
          "Scene::importJointLimitsFromConfig() or RuckigOptions::max_acceleration.");
    }
    max_acc[i] = raw_acc * options.acceleration_scale;

    const double raw_jerk =
        options.max_jerk.has_value() ? (*options.max_jerk)[idx] : jerk_limit_[idx];
    if (!std::isfinite(raw_jerk) || raw_jerk <= 0.0 || raw_jerk >= kMaxFiniteLimit) {
      return tl::make_unexpected(
          "Joint '" + dof_names_[i] +
          "' has an invalid or unlimited jerk limit. Set limits via "
          "Scene::importJointLimitsFromConfig() or RuckigOptions::max_jerk.");
    }
    max_jerk[i] = raw_jerk * options.jerk_scale;
  }

  return {};
}

tl::expected<JointTrajectory, std::string>
TrajectoryGeneratorRuckig::generate(const JointConfiguration& start,
                                    const JointConfiguration& target,
                                    const std::optional<RuckigOptions>& options) {
  const RuckigOptions& eff_options = options.has_value() ? *options : options_;
  if (options.has_value()) {
    if (const auto valid = eff_options.validate(); !valid) {
      return tl::make_unexpected(valid.error());
    }
  }

  const auto validate_config = [&](const JointConfiguration& cfg,
                                   const char* label) -> tl::expected<void, std::string> {
    if (!cfg.joint_names.empty() && cfg.joint_names != joint_names_) {
      return tl::make_unexpected(std::string(label) +
                                 " joint_names do not match the generator's joint names.");
    }
    if (eff_options.control_interface == RuckigControlInterface::Position) {
      if (cfg.positions.size() != q_indices_.size()) {
        return tl::make_unexpected(
            std::string(label) + " positions size (" + std::to_string(cfg.positions.size()) +
            ") does not match group position DOFs (" + std::to_string(q_indices_.size()) + ").");
      }
    } else if (cfg.positions.size() != 0 && cfg.positions.size() != q_indices_.size()) {
      return tl::make_unexpected(std::string(label) + " positions size (" +
                                 std::to_string(cfg.positions.size()) +
                                 ") must be empty or match group position DOFs (" +
                                 std::to_string(q_indices_.size()) + ").");
    }
    if (cfg.velocities.size() != 0 && std::cmp_not_equal(cfg.velocities.size(), dofs_)) {
      return tl::make_unexpected(
          std::string(label) + " velocities size (" + std::to_string(cfg.velocities.size()) +
          ") must be empty or match group DOFs (" + std::to_string(dofs_) + ").");
    }
    if (cfg.accelerations.size() != 0 && std::cmp_not_equal(cfg.accelerations.size(), dofs_)) {
      return tl::make_unexpected(
          std::string(label) + " accelerations size (" + std::to_string(cfg.accelerations.size()) +
          ") must be empty or match group DOFs (" + std::to_string(dofs_) + ").");
    }
    return {};
  };

  if (const auto ok = validate_config(start, "start"); !ok) {
    return tl::make_unexpected(ok.error());
  }
  if (const auto ok = validate_config(target, "target"); !ok) {
    return tl::make_unexpected(ok.error());
  }

  // Use local Ruckig instances so offline generate() never mutates online update() state.
  ruckig::Ruckig<ruckig::DynamicDOFs> otg(dofs_, eff_options.dt);
  ruckig::InputParameter<ruckig::DynamicDOFs> input(dofs_);
  ruckig::Trajectory<ruckig::DynamicDOFs> trajectory(dofs_);

  if (const auto limits_ok = resolveEffectiveLimits(eff_options, input.max_velocity,
                                                    input.max_acceleration, input.max_jerk);
      !limits_ok) {
    return tl::make_unexpected(limits_ok.error());
  }

  input.control_interface = toRuckigControlInterface(eff_options.control_interface);
  input.synchronization = toRuckigSynchronization(eff_options.synchronization);
  input.duration_discretization =
      toRuckigDurationDiscretization(eff_options.duration_discretization);
  input.minimum_duration = eff_options.minimum_duration;

  Eigen::VectorXd start_collapsed = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd target_collapsed = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  if (start.positions.size() > 0) {
    const auto maybe_start =
        collapseContinuousJointPositions(*scene_, group_name_, start.positions);
    if (!maybe_start) {
      return tl::make_unexpected("Failed to collapse start positions: " + maybe_start.error());
    }
    start_collapsed = maybe_start.value();
  }
  if (target.positions.size() > 0) {
    const auto maybe_target =
        collapseContinuousJointPositions(*scene_, group_name_, target.positions);
    if (!maybe_target) {
      return tl::make_unexpected("Failed to collapse target positions: " + maybe_target.error());
    }
    target_collapsed = maybe_target.value();
  }

  for (const auto dof_idx : continuous_dof_indices_) {
    const auto idx = static_cast<Eigen::Index>(dof_idx);
    const double delta =
        std::remainder(target_collapsed[idx] - start_collapsed[idx], 2.0 * std::numbers::pi);
    target_collapsed[idx] = start_collapsed[idx] + delta;
  }

  Eigen::VectorXd start_vel = (start.velocities.size() > 0)
                                  ? start.velocities
                                  : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd start_acc = (start.accelerations.size() > 0)
                                  ? start.accelerations
                                  : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd target_vel = (target.velocities.size() > 0)
                                   ? target.velocities
                                   : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd target_acc = (target.accelerations.size() > 0)
                                   ? target.accelerations
                                   : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  if (!planar_dof_indices_.empty()) {
    planarBodyToWorld(planar_dof_indices_, start_collapsed, start_vel, start_acc);
    planarBodyToWorld(planar_dof_indices_, target_collapsed, target_vel, target_acc);
  }

  copyEigenToStd(start_collapsed, input.current_position);
  copyEigenToStd(target_collapsed, input.target_position);
  copyEigenToStd(start_vel, input.current_velocity);
  copyEigenToStd(start_acc, input.current_acceleration);
  copyEigenToStd(target_vel, input.target_velocity);
  copyEigenToStd(target_acc, input.target_acceleration);

  const auto result = otg.calculate(input, trajectory);
  if (result != ruckig::Result::Working && result != ruckig::Result::Finished) {
    return tl::make_unexpected(ruckigResultToString(result));
  }

  if (eff_options.check_position_limits &&
      eff_options.control_interface == RuckigControlInterface::Position) {
    const auto extrema = trajectory.get_position_extrema();
    for (size_t i = 0; i < dofs_; ++i) {
      if (!bounded_dof_mask_[i]) {
        continue;
      }
      const auto idx = static_cast<Eigen::Index>(i);
      if (pos_lower_[idx] > -kMaxFiniteLimit &&
          extrema[i].min < pos_lower_[idx] - kPositionLimitTolerance) {
        return tl::make_unexpected("Generated trajectory violates lower position limit on joint '" +
                                   dof_names_[i] + "': min=" + std::to_string(extrema[i].min) +
                                   " < limit=" + std::to_string(pos_lower_[idx]) + ".");
      }
      if (pos_upper_[idx] < kMaxFiniteLimit &&
          extrema[i].max > pos_upper_[idx] + kPositionLimitTolerance) {
        return tl::make_unexpected("Generated trajectory violates upper position limit on joint '" +
                                   dof_names_[i] + "': max=" + std::to_string(extrema[i].max) +
                                   " > limit=" + std::to_string(pos_upper_[idx]) + ".");
      }
    }
  }

  const double duration = trajectory.get_duration();
  std::vector<double> sample_times;
  if (duration <= 0.0) {
    sample_times.push_back(0.0);
  } else {
    const auto num_steps = static_cast<size_t>(std::ceil(duration / eff_options.dt));
    sample_times.reserve(num_steps + 1);
    for (size_t i = 0; i <= num_steps; ++i) {
      const double t = std::min(static_cast<double>(i) * eff_options.dt, duration);
      if (!sample_times.empty() && (t - sample_times.back()) <= kTimeEpsilon) {
        continue;
      }
      sample_times.push_back(t);
    }
  }

  JointTrajectory traj;
  traj.joint_names = joint_names_;
  traj.times = std::move(sample_times);
  traj.positions.reserve(traj.times.size());
  traj.velocities.reserve(traj.times.size());
  traj.accelerations.reserve(traj.times.size());

  std::vector<double> pos(dofs_);
  std::vector<double> vel(dofs_);
  std::vector<double> acc(dofs_);
  Eigen::VectorXd pos_eigen(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd vel_eigen(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd acc_eigen(static_cast<Eigen::Index>(dofs_));

  std::optional<SceneContext> scene_context;
  if (eff_options.check_collisions) {
    scene_context.emplace(*scene_);
  }

  for (size_t k = 0; k < traj.times.size(); ++k) {
    const double t = traj.times[k];
    trajectory.at_time(t, pos, vel, acc);
    copyStdToEigen(pos, pos_eigen);
    copyStdToEigen(vel, vel_eigen);
    copyStdToEigen(acc, acc_eigen);
    if (!planar_dof_indices_.empty()) {
      planarWorldToBody(planar_dof_indices_, pos_eigen, vel_eigen, acc_eigen);
    }

    const auto maybe_expanded = expandContinuousJointPositions(*scene_, group_name_, pos_eigen);
    if (!maybe_expanded) {
      return tl::make_unexpected("Failed to expand continuous joint positions: " +
                                 maybe_expanded.error());
    }
    if (scene_context.has_value()) {
      const auto q_full = scene_->toFullJointPositions(group_name_, maybe_expanded.value());
      if (scene_context->hasCollisions(q_full)) {
        return tl::make_unexpected("Generated trajectory is in collision at sample " +
                                   std::to_string(k) + " (t=" + std::to_string(t) + " s).");
      }
    }

    traj.positions.push_back(maybe_expanded.value());
    traj.velocities.push_back(vel_eigen);
    traj.accelerations.push_back(acc_eigen);
  }

  return traj;
}

tl::expected<RuckigStepResult, std::string>
TrajectoryGeneratorRuckig::update(const JointConfiguration& current,
                                  const JointConfiguration& target) {
  const auto validate_config = [&](const JointConfiguration& cfg,
                                   const char* label) -> tl::expected<void, std::string> {
    if (!cfg.joint_names.empty() && cfg.joint_names != joint_names_) {
      return tl::make_unexpected(std::string(label) +
                                 " joint_names do not match the generator's joint names.");
    }
    if (options_.control_interface == RuckigControlInterface::Position) {
      if (cfg.positions.size() != q_indices_.size()) {
        return tl::make_unexpected(
            std::string(label) + " positions size (" + std::to_string(cfg.positions.size()) +
            ") does not match group position DOFs (" + std::to_string(q_indices_.size()) + ").");
      }
    } else if (cfg.positions.size() != 0 && cfg.positions.size() != q_indices_.size()) {
      return tl::make_unexpected(std::string(label) + " positions size (" +
                                 std::to_string(cfg.positions.size()) +
                                 ") must be empty or match group position DOFs (" +
                                 std::to_string(q_indices_.size()) + ").");
    }
    if (cfg.velocities.size() != 0 && std::cmp_not_equal(cfg.velocities.size(), dofs_)) {
      return tl::make_unexpected(
          std::string(label) + " velocities size (" + std::to_string(cfg.velocities.size()) +
          ") must be empty or match group DOFs (" + std::to_string(dofs_) + ").");
    }
    if (cfg.accelerations.size() != 0 && std::cmp_not_equal(cfg.accelerations.size(), dofs_)) {
      return tl::make_unexpected(
          std::string(label) + " accelerations size (" + std::to_string(cfg.accelerations.size()) +
          ") must be empty or match group DOFs (" + std::to_string(dofs_) + ").");
    }
    return {};
  };

  if (const auto ok = validate_config(current, "current"); !ok) {
    return tl::make_unexpected(ok.error());
  }
  if (const auto ok = validate_config(target, "target"); !ok) {
    return tl::make_unexpected(ok.error());
  }

  auto& input = impl_->input;
  auto& output = impl_->output;

  if (const auto limits_ok = resolveEffectiveLimits(options_, input.max_velocity,
                                                    input.max_acceleration, input.max_jerk);
      !limits_ok) {
    return tl::make_unexpected(limits_ok.error());
  }

  input.control_interface = toRuckigControlInterface(options_.control_interface);
  input.synchronization = toRuckigSynchronization(options_.synchronization);
  input.duration_discretization = toRuckigDurationDiscretization(options_.duration_discretization);
  input.minimum_duration = options_.minimum_duration;

  Eigen::VectorXd current_collapsed = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd target_collapsed = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  if (current.positions.size() > 0) {
    const auto maybe_cur =
        collapseContinuousJointPositions(*scene_, group_name_, current.positions);
    if (!maybe_cur) {
      return tl::make_unexpected("Failed to collapse current positions: " + maybe_cur.error());
    }
    current_collapsed = maybe_cur.value();
  }
  if (target.positions.size() > 0) {
    const auto maybe_tgt = collapseContinuousJointPositions(*scene_, group_name_, target.positions);
    if (!maybe_tgt) {
      return tl::make_unexpected("Failed to collapse target positions: " + maybe_tgt.error());
    }
    target_collapsed = maybe_tgt.value();
  }

  // Keep continuous joints unwrapped relative to the previous output and absorb cos/sin <-> atan2
  // round-trip noise so Ruckig's exact input equality check does not trigger spurious
  // recalculations.
  for (const auto dof_idx : continuous_dof_indices_) {
    const auto idx = static_cast<Eigen::Index>(dof_idx);
    if (impl_->has_last_output) {
      const double cur_delta = std::remainder(
          current_collapsed[idx] - impl_->last_unwrapped_pos[dof_idx], 2.0 * std::numbers::pi);
      current_collapsed[idx] = (std::abs(cur_delta) <= kTimeEpsilon)
                                   ? impl_->last_unwrapped_pos[dof_idx]
                                   : impl_->last_unwrapped_pos[dof_idx] + cur_delta;
    }
    const double tgt_delta =
        std::remainder(target_collapsed[idx] - current_collapsed[idx], 2.0 * std::numbers::pi);
    const double unwrapped_tgt = current_collapsed[idx] + tgt_delta;
    if (impl_->has_last_output &&
        std::abs(unwrapped_tgt - input.target_position[dof_idx]) <= kTimeEpsilon) {
      target_collapsed[idx] = input.target_position[dof_idx];
    } else {
      target_collapsed[idx] = unwrapped_tgt;
    }
  }

  Eigen::VectorXd cur_vel = (current.velocities.size() > 0)
                                ? current.velocities
                                : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd cur_acc = (current.accelerations.size() > 0)
                                ? current.accelerations
                                : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd tgt_vel = (target.velocities.size() > 0)
                                ? target.velocities
                                : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  Eigen::VectorXd tgt_acc = (target.accelerations.size() > 0)
                                ? target.accelerations
                                : Eigen::VectorXd::Zero(static_cast<Eigen::Index>(dofs_));
  if (!planar_dof_indices_.empty()) {
    planarBodyToWorld(planar_dof_indices_, current_collapsed, cur_vel, cur_acc);
    planarBodyToWorld(planar_dof_indices_, target_collapsed, tgt_vel, tgt_acc);
    if (impl_->has_last_output) {
      for (const auto idx_u : planar_dof_indices_) {
        for (size_t c = 0; c < 2; ++c) {
          const size_t dof = idx_u + c;
          const auto idx = static_cast<Eigen::Index>(dof);
          if (std::abs(cur_vel[idx] - impl_->last_world_vel[dof]) <= kTimeEpsilon) {
            cur_vel[idx] = impl_->last_world_vel[dof];
          }
          if (std::abs(cur_acc[idx] - impl_->last_world_acc[dof]) <= kTimeEpsilon) {
            cur_acc[idx] = impl_->last_world_acc[dof];
          }
          if (std::abs(tgt_vel[idx] - input.target_velocity[dof]) <= kTimeEpsilon) {
            tgt_vel[idx] = input.target_velocity[dof];
          }
          if (std::abs(tgt_acc[idx] - input.target_acceleration[dof]) <= kTimeEpsilon) {
            tgt_acc[idx] = input.target_acceleration[dof];
          }
        }
      }
    }
  }

  copyEigenToStd(current_collapsed, input.current_position);
  copyEigenToStd(target_collapsed, input.target_position);
  copyEigenToStd(cur_vel, input.current_velocity);
  copyEigenToStd(cur_acc, input.current_acceleration);
  copyEigenToStd(tgt_vel, input.target_velocity);
  copyEigenToStd(tgt_acc, input.target_acceleration);

  const auto result = impl_->otg.update(input, output);
  if (result != ruckig::Result::Working && result != ruckig::Result::Finished) {
    return tl::make_unexpected(ruckigResultToString(result));
  }

  if (output.new_calculation && options_.check_position_limits &&
      options_.control_interface == RuckigControlInterface::Position) {
    const auto extrema = output.trajectory.get_position_extrema();
    for (size_t i = 0; i < dofs_; ++i) {
      if (!bounded_dof_mask_[i]) {
        continue;
      }
      const auto idx = static_cast<Eigen::Index>(i);
      if (pos_lower_[idx] > -kMaxFiniteLimit &&
          extrema[i].min < pos_lower_[idx] - kPositionLimitTolerance) {
        reset();
        return tl::make_unexpected("Trajectory violates lower position limit on joint '" +
                                   dof_names_[i] + "': min=" + std::to_string(extrema[i].min) +
                                   " < limit=" + std::to_string(pos_lower_[idx]) + ".");
      }
      if (pos_upper_[idx] < kMaxFiniteLimit &&
          extrema[i].max > pos_upper_[idx] + kPositionLimitTolerance) {
        reset();
        return tl::make_unexpected("Trajectory violates upper position limit on joint '" +
                                   dof_names_[i] + "': max=" + std::to_string(extrema[i].max) +
                                   " > limit=" + std::to_string(pos_upper_[idx]) + ".");
      }
    }
  }

  impl_->last_unwrapped_pos = output.new_position;
  impl_->last_world_vel = output.new_velocity;
  impl_->last_world_acc = output.new_acceleration;
  impl_->has_last_output = true;

  copyStdToEigen(output.new_position, impl_->collapsed_pos_scratch);
  copyStdToEigen(output.new_velocity, impl_->state_vel_scratch);
  copyStdToEigen(output.new_acceleration, impl_->state_acc_scratch);
  if (!planar_dof_indices_.empty()) {
    planarWorldToBody(planar_dof_indices_, impl_->collapsed_pos_scratch, impl_->state_vel_scratch,
                      impl_->state_acc_scratch);
  }

  const auto maybe_expanded =
      expandContinuousJointPositions(*scene_, group_name_, impl_->collapsed_pos_scratch);
  if (!maybe_expanded) {
    return tl::make_unexpected("Failed to expand continuous joint positions: " +
                               maybe_expanded.error());
  }

  RuckigStepResult step_result;
  step_result.status =
      (result == ruckig::Result::Finished) ? RuckigStatus::Finished : RuckigStatus::Working;
  step_result.state.joint_names = joint_names_;
  step_result.state.positions = maybe_expanded.value();
  step_result.state.velocities = impl_->state_vel_scratch;
  step_result.state.accelerations = impl_->state_acc_scratch;
  step_result.time = output.time;
  step_result.duration = output.trajectory.get_duration();
  step_result.new_calculation = output.new_calculation;

  return step_result;
}

}  // namespace roboplan
