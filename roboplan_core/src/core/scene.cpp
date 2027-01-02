#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <limits>
#include <map>
#include <numbers>
#include <numeric>
#include <optional>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include <tinyxml2.h>
#include <tl/expected.hpp>
#include <yaml-cpp/yaml.h>

#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/collision/broadphase.hpp>
#include <pinocchio/collision/distance.hpp>
#include <pinocchio/parsers/mjcf.hpp>
#include <pinocchio/parsers/srdf.hpp>
#include <pinocchio/parsers/urdf.hpp>
#include <yaml-cpp/yaml.h>

#include <roboplan/core/scene.hpp>
#include <roboplan/core/scene_context.hpp>
#include <roboplan/core/scene_utils.hpp>

#include "collision_margins.hpp"

namespace {

/// @brief Tolerance for the norm of continuous joint values (in the form cos(theta), sin(theta))
/// to be on the unit circle.
constexpr double kUnitCircleTol = 1.0e-6;

/// @brief Default position bound, in meters, for planar and floating joint translation when
/// randomly sampling.
/// @details TODO Make this more configurable by users.
constexpr double kDefaultPlanarJointTranslationLimit = 2.0;

}  // namespace

namespace roboplan {

std::string loadTextFile(const std::filesystem::path& path) {
  if (!std::filesystem::exists(path)) {
    throw std::runtime_error("File not found: " + path.string());
  }
  auto size = std::filesystem::file_size(path);
  std::string content(size, '\0');
  std::ifstream in(path, std::ios::binary);
  in.read(&content[0], size);
  return content;
}

YAML::Node loadJointLimitsConfig(const std::filesystem::path& path) {
  if (!std::filesystem::exists(path)) {
    throw std::runtime_error("File not found: " + path.string());
  }
  return YAML::LoadFile(path.string());
}

PinocchioSceneDescription
loadUrdfSceneDescriptionFromXml(const std::string& urdf_xml,
                                const std::vector<std::filesystem::path>& package_paths) {
  PinocchioSceneDescription description;
  pinocchio::urdf::buildModelFromXML(urdf_xml, description.model, /*verbose*/ false,
                                     /*mimic*/ true);

  std::vector<std::string> package_paths_str;
  package_paths_str.reserve(package_paths.size());
  for (const auto& path : package_paths) {
    package_paths_str.push_back(path.string());
  }
  pinocchio::urdf::buildGeom(description.model, std::istringstream(urdf_xml), pinocchio::COLLISION,
                             description.collision_model, package_paths_str);
  description.collision_model.addAllCollisionPairs();
  return description;
}

PinocchioSceneDescription
loadUrdfSceneDescription(const std::filesystem::path& urdf_path,
                         const std::vector<std::filesystem::path>& package_paths) {
  return loadUrdfSceneDescriptionFromXml(loadTextFile(urdf_path), package_paths);
}

PinocchioSceneDescription loadMjcfModel(const std::filesystem::path& mjcf_path) {
  PinocchioSceneDescription description;
  pinocchio::mjcf::buildModel(mjcf_path.string(), description.model);
  pinocchio::mjcf::buildGeom(description.model, mjcf_path.string(), pinocchio::COLLISION,
                             description.collision_model);
  description.collision_model.addAllCollisionPairs();
  return description;
}

std::string collidingPairToString(const std::pair<std::string, std::string>& pair) {
  return pair.first + " <-> " + pair.second;
}

Scene::Scene(const std::string& name, const PinocchioSceneDescription& description)
    : name_{name}, model_{description.model}, collision_model_{description.collision_model} {
  // Initialize the RNG to be pseudorandom. You can use setRngSeed() to fix this.
  std::random_device rd;
  rng_gen_ = std::mt19937(rd());

  // Create additional robot information.
  size_t q_idx = 0;
  joint_names_.reserve(model_.njoints - 1);
  actuated_joint_names_.reserve((model_.njoints - 1) - model_.mimicking_joints.size());
  for (int idx = 1; idx < model_.njoints; ++idx) {  // omits "universe" joint.
    const auto& joint_name = model_.names.at(idx);
    joint_names_.push_back(joint_name);

    const auto& joint = model_.joints.at(idx);
    if (joint.shortname() == "JointModelMimic") {
      // Mimic joint info is extracted later, in applyMimicJointLimits().
      continue;
    }
    actuated_joint_names_.push_back(joint_name);

    if (!kPinocchioJointTypeMap.contains(joint.shortname())) {
      throw std::runtime_error("Joint '" + joint_name + "' was parsed as a joint of type '" +
                               joint.shortname() + "' but this is not in the RoboPlan joint map.");
    }
    auto info = JointInfo(kPinocchioJointTypeMap.at(joint.shortname()));
    switch (info.type) {
    case JointType::PRISMATIC:
    case JointType::REVOLUTE:
      info.limits.min_position[0] = model_.lowerPositionLimit(q_idx);
      info.limits.max_position[0] = model_.upperPositionLimit(q_idx);
      break;
    case JointType::PLANAR:
      // Only the position limits need to be incorporated, as orientation is unlimited.
      for (size_t dof = 0; dof < 2; ++dof) {
        info.limits.min_position[dof] = model_.lowerPositionLimit(q_idx + dof);
        info.limits.max_position[dof] = model_.upperPositionLimit(q_idx + dof);
      }
      break;
    case JointType::FLOATING:
      // Only the position limits need to be incorporated, as orientation is unlimited.
      for (size_t dof = 0; dof < 3; ++dof) {
        info.limits.min_position[dof] = model_.lowerPositionLimit(q_idx + dof);
        info.limits.max_position[dof] = model_.upperPositionLimit(q_idx + dof);
      }
      break;
    default:  // Includes continuous joints, where no operation is needed.
      break;
    }
    q_idx += info.num_position_dofs;

    const auto v_start = model_.idx_vs.at(idx);
    for (size_t dof = 0; dof < info.num_velocity_dofs; ++dof) {
      info.limits.max_velocity[dof] = model_.velocityLimit(v_start + dof);
      info.limits.max_acceleration[dof] =
          sanitizeLimit(model_.upperAccelerationLimit(v_start + dof));
      info.limits.max_jerk[dof] = sanitizeLimit(model_.upperJerkLimit(v_start + dof));
    }

    joint_info_map_.emplace(joint_name, info);
  }

  // Add the mimic joint information once all the other joints have been parsed.
  applyMimicJointLimits();

  // Everything in the collision model at this point belongs to the robot itself. Objects added
  // later append, so this list remains valid for the Scene's lifetime.
  robot_collision_geometry_ids_.resize(collision_model_.ngeoms);
  std::iota(robot_collision_geometry_ids_.begin(), robot_collision_geometry_ids_.end(), 0);

  // Create auxiliary model info.
  frame_map_ = createFrameMap(model_);
  joint_group_info_map_ = createDefaultJointGroupInfo(model_);

  model_data_ = pinocchio::Data(model_);
  refreshCollisionData();

  // Initialize the current state of the scene.
  cur_state_ = JointConfiguration{.joint_names = actuated_joint_names_,
                                  .positions = pinocchio::neutral(model_),
                                  .velocities = Eigen::VectorXd::Zero(model_.nv),
                                  .accelerations = Eigen::VectorXd::Zero(model_.nv)};
}

std::unique_ptr<Scene> Scene::clone(const std::optional<std::string>& name) const {
  // can't use make_unique here because it doesn't have access to private members...
  auto scene = std::unique_ptr<Scene>(new Scene(*this));
  if (name) {
    scene->name_ = *name;
  }
  scene->refreshCollisionData();
  return scene;
}

void Scene::applyMimicJointLimits() {
  const auto num_mimics = model_.mimicked_joints.size();
  for (size_t idx = 0; idx < num_mimics; ++idx) {
    const auto mimicking_idx = model_.mimicking_joints[idx];
    const auto& mimicking_joint_name = model_.names[mimicking_idx];
    const auto& mimicking_joint = model_.joints[mimicking_idx];

    const auto mimicked_idx = model_.mimicked_joints[idx];
    const auto& mimicked_joint_name = model_.names[mimicked_idx];

    auto* mimic_joint = boost::get<pinocchio::JointModelMimic>(&mimicking_joint);
    const auto mimicked_joint_info = joint_info_map_.at(mimicked_joint_name);
    auto info = JointInfo(mimicked_joint_info.type);
    info.mimic_info = JointMimicInfo{
        .mimicked_joint_name = mimicked_joint_name,
        .scaling = mimic_joint->scaling(),
        .offset = mimic_joint->offset(),
    };

    // Compute derived joint limits.
    // If the scaling is negative, the position limits have to be swapped.
    if (mimic_joint->scaling() > 0.0) {
      info.limits.min_position =
          (mimicked_joint_info.limits.min_position.array() * mimic_joint->scaling() +
           mimic_joint->offset())
              .matrix();
      info.limits.max_position =
          (mimicked_joint_info.limits.max_position.array() * mimic_joint->scaling() +
           mimic_joint->offset())
              .matrix();
    } else {
      info.limits.min_position =
          (mimicked_joint_info.limits.max_position.array() * mimic_joint->scaling() +
           mimic_joint->offset())
              .matrix();
      info.limits.max_position =
          (mimicked_joint_info.limits.min_position.array() * mimic_joint->scaling() +
           mimic_joint->offset())
              .matrix();
    }
    const auto scaling_abs = std::abs(mimic_joint->scaling());
    info.limits.max_velocity = mimicked_joint_info.limits.max_velocity * scaling_abs;
    info.limits.max_acceleration = mimicked_joint_info.limits.max_acceleration * scaling_abs;
    info.limits.max_jerk = mimicked_joint_info.limits.max_jerk * scaling_abs;
    joint_info_map_.insert_or_assign(mimicking_joint_name, std::move(info));
  }
}

void Scene::importJointLimitsFromConfig(const YAML::Node& yaml_config) {
  for (auto& [joint_name, info] : joint_info_map_) {
    if (info.mimic_info) {
      continue;
    }

    const int nv = static_cast<int>(info.num_velocity_dofs);
    std::optional<YAML::Node> maybe_min_pos_limits;
    std::optional<YAML::Node> maybe_max_pos_limits;
    std::optional<YAML::Node> maybe_vel_limits;
    std::optional<YAML::Node> maybe_acc_limits;
    std::optional<YAML::Node> maybe_jerk_limits;
    if (yaml_config["joint_limits"] && yaml_config["joint_limits"][joint_name]) {
      const auto& limits_config = yaml_config["joint_limits"][joint_name];
      if (limits_config["min_position"]) {
        maybe_min_pos_limits = limits_config["min_position"];
        if (!maybe_min_pos_limits->IsSequence() ||
            (maybe_min_pos_limits->size() != static_cast<size_t>(nv))) {
          throw std::runtime_error("Minimum position limits for joint '" + joint_name +
                                   "' must be a sequence of size " + std::to_string(nv) + ".");
        }
      }
      if (limits_config["max_position"]) {
        maybe_max_pos_limits = limits_config["max_position"];
        if (!maybe_max_pos_limits->IsSequence() ||
            (maybe_max_pos_limits->size() != static_cast<size_t>(nv))) {
          throw std::runtime_error("Maximum position limits for joint '" + joint_name +
                                   "' must be a sequence of size " + std::to_string(nv) + ".");
        }
      }
      if (limits_config["max_velocity"]) {
        maybe_vel_limits = limits_config["max_velocity"];
        if (!maybe_vel_limits->IsSequence() ||
            (maybe_vel_limits->size() != static_cast<size_t>(nv))) {
          throw std::runtime_error("Velocity limits for joint '" + joint_name +
                                   "' must be a sequence of size " + std::to_string(nv) + ".");
        }
      }
      if (limits_config["max_acceleration"]) {
        maybe_acc_limits = limits_config["max_acceleration"];
        if (!maybe_acc_limits->IsSequence() ||
            (maybe_acc_limits->size() != static_cast<size_t>(nv))) {
          throw std::runtime_error("Acceleration limits for joint '" + joint_name +
                                   "' must be a sequence of size " + std::to_string(nv) + ".");
        }
      }
      if (limits_config["max_jerk"]) {
        maybe_jerk_limits = limits_config["max_jerk"];
        if (!maybe_jerk_limits->IsSequence() ||
            (maybe_jerk_limits->size() != static_cast<size_t>(nv))) {
          throw std::runtime_error("Jerk limits for joint '" + joint_name +
                                   "' must be a sequence of size " + std::to_string(nv) + ".");
        }
      }
    }
    for (int idx = 0; idx < nv; ++idx) {
      // Position limits are overridden per velocity-space DOF. Free-rotating DOFs (continuous
      // joints and the orientation DOFs of planar/floating joints) have no meaningful position
      // limit, so any finite override is discarded with a warning; use '.inf' / '-.inf' instead.
      const bool is_free_dof = isFreeRotatingDof(info.type, idx);
      bool discarded_pos_limit = false;
      if (maybe_min_pos_limits) {
        const double val = maybe_min_pos_limits.value()[idx].as<double>();
        if (is_free_dof) {
          discarded_pos_limit |= std::isfinite(val);
        } else {
          info.limits.min_position[idx] = sanitizeLimit(val);
        }
      }
      if (maybe_max_pos_limits) {
        const double val = maybe_max_pos_limits.value()[idx].as<double>();
        if (is_free_dof) {
          discarded_pos_limit |= std::isfinite(val);
        } else {
          info.limits.max_position[idx] = sanitizeLimit(val);
        }
      }
      if (discarded_pos_limit) {
        std::cout << "Warning: joint '" << joint_name
                  << "' has a free-rotating DOF (velocity-space index " << idx
                  << "); the specified position limit was discarded. Use '.inf' and '-.inf' in the "
                     "YAML config to denote an unbounded position."
                  << std::endl;
      }
      if (maybe_vel_limits) {
        info.limits.max_velocity[idx] = maybe_vel_limits.value()[idx].as<double>();
      }
      if (maybe_acc_limits) {
        info.limits.max_acceleration[idx] =
            sanitizeLimit(maybe_acc_limits.value()[idx].as<double>());
      }
      if (maybe_jerk_limits) {
        info.limits.max_jerk[idx] = sanitizeLimit(maybe_jerk_limits.value()[idx].as<double>());
      }
    }
  }
  applyMimicJointLimits();
}

Eigen::VectorXd Scene::getCurrentJointPositionsWithMimics() const {
  return jointPositionsWithMimicsFromPinocchio(*this, cur_state_.positions);
}

tl::expected<JointInfo, std::string> Scene::getJointInfo(const std::string& joint_name) const {
  auto it = joint_info_map_.find(joint_name);
  if (it == joint_info_map_.end()) {
    return tl::make_unexpected("Joint '" + joint_name + "' is not in the scene.");
  }
  return it->second;
}

double Scene::configurationDistance(const Eigen::VectorXd& q_start,
                                    const Eigen::VectorXd& q_end) const {
  return pinocchio::distance(model_, q_start, q_end);
}

void Scene::setRngSeed(unsigned int seed) { rng_gen_ = std::mt19937(seed); }

Eigen::VectorXd Scene::randomPositions() { return randomPositions(rng_gen_); }

Eigen::VectorXd Scene::randomPositions(std::mt19937& rng) const {
  Eigen::VectorXd positions(model_.nq);
  randomizeJointPositions(rng, joint_names_, positions);
  return positions;
}

void Scene::randomizeJointPositions(const std::vector<std::string>& joint_names,
                                    Eigen::VectorXd& q) {
  randomizeJointPositions(rng_gen_, joint_names, q);
}

void Scene::randomizeJointPositions(std::mt19937& rng_gen,
                                    const std::vector<std::string>& joint_names,
                                    Eigen::VectorXd& q) const {
  for (const auto& joint_name : joint_names) {
    const auto& info = joint_info_map_.at(joint_name);
    if (info.mimic_info) {
      continue;  // Mimic joints have nq=0; only sample actuated coordinates.
    }

    const auto q_idx = model_.idx_qs.at(model_.getJointId(joint_name));
    switch (info.type) {
    case JointType::FLOATING: {
      for (size_t dof = 0; dof < 3; ++dof) {
        auto lo = info.limits.min_position[dof];
        auto hi = info.limits.max_position[dof];
        if (!std::isfinite(hi - lo) || lo >= hi) {
          lo = -kDefaultPlanarJointTranslationLimit;
          hi = kDefaultPlanarJointTranslationLimit;
        }
        q(q_idx + dof) = std::uniform_real_distribution<double>(lo, hi)(rng_gen);
      }
      // A normalized Gaussian 4-vector is uniform over rotations.
      std::normal_distribution<double> normal_dist;
      Eigen::Vector4d quat;
      do {
        quat = Eigen::Vector4d::NullaryExpr([&]() { return normal_dist(rng_gen); });
      } while (quat.squaredNorm() < kUnitCircleTol);
      q.segment<4>(q_idx + 3) = quat.normalized();
      break;
    }
    case JointType::CONTINUOUS: {
      // Special case for continuous joints, since the format is [cos(theta), sin(theta)].
      const auto angle =
          std::uniform_real_distribution<double>(-std::numbers::pi, std::numbers::pi)(rng_gen);
      q(q_idx) = std::cos(angle);
      q(q_idx + 1) = std::sin(angle);
      break;
    }
    case JointType::PLANAR: {
      for (size_t dof = 0; dof < 2; ++dof) {
        auto lo = info.limits.min_position[dof];
        auto hi = info.limits.max_position[dof];
        if (!std::isfinite(hi - lo) || lo >= hi) {
          lo = -kDefaultPlanarJointTranslationLimit;
          hi = kDefaultPlanarJointTranslationLimit;
        }
        q(q_idx + dof) = std::uniform_real_distribution<double>(lo, hi)(rng_gen);
      }
      const auto angle =
          std::uniform_real_distribution<double>(-std::numbers::pi, std::numbers::pi)(rng_gen);
      q(q_idx + 2) = std::cos(angle);
      q(q_idx + 3) = std::sin(angle);
      break;
    }
    default:  // Generic case, including revolute and prismatic.
      for (size_t dof = 0; dof < info.num_position_dofs; ++dof) {
        const auto& lo = info.limits.min_position[dof];
        const auto& hi = info.limits.max_position[dof];
        q(q_idx + dof) = std::uniform_real_distribution<double>(lo, hi)(rng_gen);
      }
      break;
    }
  }
}

std::optional<Eigen::VectorXd> Scene::randomCollisionFreePositions(size_t max_samples) {
  return randomCollisionFreePositions(joint_names_, Eigen::VectorXd::Zero(model_.nq), max_samples);
}

std::optional<Eigen::VectorXd>
Scene::randomCollisionFreePositions(const std::vector<std::string>& joint_names,
                                    const Eigen::VectorXd& q_reference, size_t max_samples) {
  if (q_reference.size() != model_.nq) {
    throw std::invalid_argument(
        "Scene::randomCollisionFreePositions: expected " + std::to_string(model_.nq) +
        " configuration values (model.nq), got " + std::to_string(q_reference.size()) + ".");
  }
  Eigen::VectorXd positions = q_reference;
  for (size_t idx = 0; idx < max_samples; ++idx) {
    randomizeJointPositions(rng_gen_, joint_names, positions);
    if (!hasCollisions(positions)) {
      return positions;
    }
  }
  return std::nullopt;
}

tl::expected<void, std::string>
Scene::setCollisionMargins(double default_margin, const std::map<std::string, double>& overrides) {
  auto margins = detail::resolveCollisionMargins(*this, default_margin, overrides);
  if (!margins) {
    return tl::make_unexpected(margins.error());
  }
  default_collision_margin_ = default_margin;
  collision_margin_overrides_ = std::move(*margins);
  detail::applyCollisionMargins(collision_model_, collision_model_data_, default_collision_margin_,
                                collision_margin_overrides_);
  return {};
}

void Scene::refreshCollisionData() {
  collision_model_data_ = pinocchio::GeometryData(collision_model_);
  collision_margin_overrides_.resize(collision_model_.ngeoms);
  detail::applyCollisionMargins(collision_model_, collision_model_data_, default_collision_margin_,
                                collision_margin_overrides_);
  rebuildBroadphaseManager();
}

void Scene::rebuildBroadphaseManager() {
  // Any caller that reaches here changed the number of geometries or collision pairs, which is
  // exactly what makes an existing SceneContext's fixed-size scratch the wrong shape.
  ++geometry_version_;

  // The manager caches AABB-tree state and pointers into collision_model_/collision_model_data_,
  // so it is rebuilt from scratch whenever the collision data is (re)assigned.
  broadphase_manager_.emplace(&model_, &collision_model_, &collision_model_data_);

  // Initialize geometry world placements before the first AABB-tree refit. Without this the world
  // transforms are uninitialized, which makes the underlying coal manager throw on degenerate
  // bounding volumes. The per-query path overwrites these placements on every call.
  pinocchio::updateGeometryPlacements(model_, model_data_, collision_model_, collision_model_data_,
                                      pinocchio::neutral(model_));
  broadphase_manager_->update(/*compute_local_aabb=*/true);
}

bool Scene::hasCollisions(const Eigen::VectorXd& q, const bool debug) const {
  if (!debug) {
    // Fast path: broadphase AABB-tree culling, stopping at the first collision. The one-shot
    // overload runs forward kinematics, updates geometry placements + the AABB tree, then collides.
    return pinocchio::computeCollisions(model_, model_data_, *broadphase_manager_, q,
                                        /*stopAtFirstCollision=*/true);
  }

  // Debug path: the naive backend evaluates every pair (no stop-at-first) so all colliding pairs
  // can be printed; the broadphase fast path stops at the first collision.
  const auto pairs = getCollidingPairs(q);
  for (const auto& pair : pairs) {
    std::cout << "Collision detected between " << collidingPairToString(pair) << std::endl;
  }
  return !pairs.empty();
}

std::vector<std::pair<std::string, std::string>>
Scene::getCollidingPairs(const Eigen::VectorXd& q) const {
  return SceneContext(*this).getCollidingPairs(q);
}

void Scene::computeCollisionDistances(const Eigen::VectorXd& q) const {
  pinocchio::computeDistances(model_, model_data_, collision_model_, collision_model_data_, q);
}

bool Scene::isValidConfiguration(const Eigen::VectorXd& q) const {
  size_t q_idx = 0;
  for (const auto& joint_name : joint_names_) {
    const auto& info = joint_info_map_.at(joint_name);
    if (info.mimic_info) {
      // Mimic joints occupy no q slots; limits are enforced on the mimicked parent above.
      continue;
    }

    switch (info.type) {
    case JointType::FLOATING:
      // The translation can be bounded, but the rotation is always valid.
      for (size_t idx = 0; idx < 3; ++idx) {
        const auto& lo = info.limits.min_position[idx];
        const auto& hi = info.limits.max_position[idx];
        if (q(q_idx + idx) < lo || q(q_idx + idx) > hi) {
          return false;
        }
      }

      // Check that the quaternion is normalized, though.
      if (std::abs(q.segment<4>(q_idx + 3).squaredNorm() - 1.0) > kUnitCircleTol) {
        return false;
      }
      break;
    case JointType::PLANAR:
      // The first 2 DOFs (translation) can be bounded, but the last (rotation) is always valid.
      // However, we still check that it is on the unit circle.
      for (size_t idx = 0; idx < 2; ++idx) {
        const auto& lo = info.limits.min_position[idx];
        const auto& hi = info.limits.max_position[idx];
        if (q(q_idx + idx) < lo || q(q_idx + idx) > hi) {
          return false;
        }
      }
      if (std::abs(std::pow(q(q_idx + 2), 2) + std::pow(q(q_idx + 3), 2) - 1.0) > kUnitCircleTol) {
        return false;
      }
      break;
    case JointType::CONTINUOUS:
      // Unbounded so always valid, but check whether the representation is on the unit circle.
      if (std::abs(std::pow(q(q_idx), 2) + std::pow(q(q_idx + 1), 2) - 1.0) > kUnitCircleTol) {
        return false;
      }
      break;
    default:
      for (size_t idx = 0; idx < info.num_position_dofs; ++idx) {
        const auto& lo = info.limits.min_position[idx];
        const auto& hi = info.limits.max_position[idx];
        if (q(q_idx + idx) < lo || q(q_idx + idx) > hi) {
          return false;
        }
      }
    }

    q_idx += info.num_position_dofs;
  }
  return true;
}

tl::expected<void, std::string>
Scene::validateReferencePositions(const Eigen::VectorXd& q_reference) const {
  if (q_reference.size() != model_.nq) {
    return tl::make_unexpected("Reference configuration has " + std::to_string(q_reference.size()) +
                               " positions, but the model has nq=" + std::to_string(model_.nq) +
                               ".");
  }
  if (!isValidConfiguration(q_reference)) {
    return tl::make_unexpected("Reference configuration violates joint limits.");
  }
  return {};
}

Eigen::VectorXd Scene::clampToValidConfiguration(const Eigen::VectorXd& q) const {
  Eigen::VectorXd result = q;
  size_t q_idx = 0;
  for (const auto& joint_name : joint_names_) {
    const auto& info = joint_info_map_.at(joint_name);
    if (info.mimic_info) {
      // Mimic joints occupy no q slots; limits are enforced on the mimicked parent above.
      continue;
    }

    switch (info.type) {
    case JointType::FLOATING: {
      for (size_t idx = 0; idx < 3; ++idx) {
        result(q_idx + idx) = std::clamp(result(q_idx + idx), info.limits.min_position[idx],
                                         info.limits.max_position[idx]);
      }
      const double norm = result.segment<4>(q_idx + 3).norm();
      if (norm > 0.0) {
        result.segment<4>(q_idx + 3) /= norm;
      } else {
        result.segment<4>(q_idx + 3) << 0.0, 0.0, 0.0, 1.0;
      }
      break;
    }
    case JointType::PLANAR: {
      // The first 2 DOFs (translation) can be bounded, but the last (rotation) is always valid.
      // However, we still renormalize it onto the unit circle.
      for (size_t idx = 0; idx < 2; ++idx) {
        const auto& lo = info.limits.min_position[idx];
        const auto& hi = info.limits.max_position[idx];
        result(q_idx + idx) = std::clamp(result(q_idx + idx), lo, hi);
      }
      const double norm = std::hypot(result(q_idx + 2), result(q_idx + 3));
      if (norm > 0.0) {
        result(q_idx + 2) /= norm;
        result(q_idx + 3) /= norm;
      } else {
        result(q_idx + 2) = 1.0;
        result(q_idx + 3) = 0.0;
      }
      break;
    }
    case JointType::CONTINUOUS: {
      // Unbounded so always valid, but renormalize the representation onto the unit circle.
      const double norm = std::hypot(result(q_idx), result(q_idx + 1));
      if (norm > 0.0) {
        result(q_idx) /= norm;
        result(q_idx + 1) /= norm;
      } else {
        result(q_idx) = 1.0;
        result(q_idx + 1) = 0.0;
      }
      break;
    }
    default:
      for (size_t idx = 0; idx < info.num_position_dofs; ++idx) {
        const auto& lo = info.limits.min_position[idx];
        const auto& hi = info.limits.max_position[idx];
        result(q_idx) = std::clamp(result(q_idx), lo, hi);
      }
    }

    q_idx += info.num_position_dofs;
  }
  return result;
}

Eigen::VectorXd Scene::toFullJointPositions(const std::string& group_name,
                                            const Eigen::VectorXd& q) const {
  return toFullJointPositions(group_name, q, cur_state_.positions);
}

Eigen::VectorXd Scene::toFullJointPositions(const std::string& group_name, const Eigen::VectorXd& q,
                                            const Eigen::VectorXd& q_reference) const {
  Eigen::VectorXd q_out = q_reference;

  const auto maybe_group_info = getJointGroupInfo(group_name);
  if (!maybe_group_info) {
    throw std::runtime_error("Failed to get full joint positions: " + maybe_group_info.error());
  }
  const auto& q_indices = maybe_group_info.value().q_indices;
  if (q_indices.size() != q.size()) {
    throw std::runtime_error("Failed to get full joint positions: Joint group '" + group_name +
                             "' has nq=" + std::to_string(q_indices.size()) +
                             " but the input positions is of size " + std::to_string(q.size()) +
                             ".");
  }

  q_out(q_indices) = q;
  return q_out;
}

Eigen::VectorXd Scene::toFullJointVelocities(const std::string& group_name,
                                             const Eigen::VectorXd& v) const {
  return toFullJointVelocities(group_name, v, cur_state_.velocities);
}

Eigen::VectorXd Scene::toFullJointVelocities(const std::string& group_name,
                                             const Eigen::VectorXd& v,
                                             const Eigen::VectorXd& v_reference) const {
  const auto maybe_group_info = getJointGroupInfo(group_name);
  if (!maybe_group_info) {
    throw std::runtime_error("Failed to get full joint velocities: " + maybe_group_info.error());
  }
  const auto& v_indices = maybe_group_info.value().v_indices;
  if (v_indices.size() != v.size()) {
    throw std::runtime_error("Failed to get full joint velocities: Joint group '" + group_name +
                             "' has nv=" + std::to_string(v_indices.size()) +
                             " but the input velocities is of size " + std::to_string(v.size()) +
                             ".");
  }

  Eigen::VectorXd v_out = v_reference;
  v_out(v_indices) = v;
  return v_out;
}

Eigen::VectorXd Scene::interpolate(const Eigen::VectorXd& q_start, const Eigen::VectorXd& q_end,
                                   const double fraction) const {
  return pinocchio::interpolate(model_, q_start, q_end, fraction);
}

void Scene::setJointPositions(const Eigen::VectorXd& positions) {
  if (positions.size() != model_.nq) {
    throw std::invalid_argument("setJointPositions: expected " + std::to_string(model_.nq) +
                                " configuration values (model.nq), got " +
                                std::to_string(positions.size()) +
                                ". For robots with mimic joints, use the mimic-enabled model "
                                "layout (not the expanded URDF DOF count).");
  }
  cur_state_.positions = positions;
}

Eigen::VectorXd Scene::integrate(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const {
  return pinocchio::integrate(model_, q, v);
}

Eigen::VectorXd Scene::difference(const Eigen::VectorXd& q_start,
                                  const Eigen::VectorXd& q_end) const {
  return pinocchio::difference(model_, q_start, q_end);
}

Eigen::Matrix4d Scene::forwardKinematics(const Eigen::VectorXd& q, const std::string& frame_name,
                                         const std::string& base_frame) const {
  return forwardKinematics(model_data_, q, frame_name, base_frame);
}

Eigen::Matrix4d Scene::forwardKinematics(pinocchio::Data& model_data, const Eigen::VectorXd& q,
                                         const std::string& frame_name,
                                         const std::string& base_frame) const {
  const auto maybe_frame_id = getFrameId(frame_name);
  if (!maybe_frame_id) {
    throw std::runtime_error("Failed to get frame ID: " + maybe_frame_id.error());
  }
  const auto frame_id = maybe_frame_id.value();

  pinocchio::forwardKinematics(model_, model_data, q);
  pinocchio::updateFramePlacement(model_, model_data, frame_id);

  // If no base_frame is specified then it's from the root frame
  if (base_frame.empty()) {
    return model_data.oMf.at(frame_id).toHomogeneousMatrix();
  }

  // Otherwise compute the incremental fk from the base_frame
  const auto maybe_base_id = getFrameId(base_frame);
  if (!maybe_base_id) {
    throw std::runtime_error("Failed to get frame ID: " + maybe_base_id.error());
  }
  const auto base_id = maybe_base_id.value();

  pinocchio::updateFramePlacement(model_, model_data, base_id);
  return (model_data.oMf.at(base_id).actInv(model_data.oMf.at(frame_id))).toHomogeneousMatrix();
}

void Scene::computeFrameJacobian(const Eigen::VectorXd& q, pinocchio::FrameIndex frame_id,
                                 pinocchio::ReferenceFrame reference_frame,
                                 Eigen::Ref<Eigen::MatrixXd> jacobian) const {
  computeFrameJacobian(model_data_, q, frame_id, reference_frame, jacobian);
}

void Scene::computeFrameJacobian(pinocchio::Data& model_data, const Eigen::VectorXd& q,
                                 pinocchio::FrameIndex frame_id,
                                 pinocchio::ReferenceFrame reference_frame,
                                 Eigen::Ref<Eigen::MatrixXd> jacobian) const {
  pinocchio::computeFrameJacobian(model_, model_data, q, frame_id, reference_frame, jacobian);
}

void Scene::computeRelativeFrameJacobian(const Eigen::VectorXd& q, pinocchio::FrameIndex frame_id,
                                         const std::string& base_frame,
                                         pinocchio::ReferenceFrame reference_frame,
                                         Eigen::Ref<Eigen::MatrixXd> jacobian) const {
  computeRelativeFrameJacobian(model_data_, q, frame_id, base_frame, reference_frame, jacobian);
}

void Scene::computeRelativeFrameJacobian(pinocchio::Data& model_data, const Eigen::VectorXd& q,
                                         pinocchio::FrameIndex frame_id,
                                         const std::string& base_frame,
                                         pinocchio::ReferenceFrame reference_frame,
                                         Eigen::Ref<Eigen::MatrixXd> jacobian) const {
  const auto maybe_base_id = getFrameId(base_frame);
  if (!maybe_base_id) {
    throw std::runtime_error("Failed to get base frame ID: " + maybe_base_id.error());
  }
  const pinocchio::FrameIndex base_id = maybe_base_id.value();

  // Compute both Jacobians in LOCAL_WORLD_ALIGNED (world orientation, body origin).
  // This avoids toActionMatrix() convention issues between Pinocchio versions.
  Eigen::MatrixXd J_ee_lwa = Eigen::MatrixXd::Zero(6, model_.nv);
  Eigen::MatrixXd J_base_lwa = Eigen::MatrixXd::Zero(6, model_.nv);
  pinocchio::computeFrameJacobian(model_, model_data, q, frame_id, pinocchio::LOCAL_WORLD_ALIGNED,
                                  J_ee_lwa);
  pinocchio::computeFrameJacobian(model_, model_data, q, base_id, pinocchio::LOCAL_WORLD_ALIGNED,
                                  J_base_lwa);

  // oMf for both frames was populated by the computeFrameJacobian calls above
  const pinocchio::SE3& T_ee = model_data.oMf.at(frame_id);
  const pinocchio::SE3& T_base = model_data.oMf.at(base_id);

  // World-frame relative Jacobian (at EE origin, world orientation), from the transport theorem
  // for the velocity of a point expressed in a moving frame.
  // Refs: Siciliano et al., "Robotics: Modelling, Planning and Control", Sec. 3.1.1,
  // Eq. (3.14); Featherstone, "Rigid Body Dynamics Algorithms", Secs. 2.2 and 2.8.
  //
  //   v_rel_lin = v_ee_lin - v_base_lin - omega_base x (p_ee - p_base)
  //             = J_ee_lwa_lin - J_base_lwa_lin + skew(dp) * J_base_lwa_ang
  //   omega_rel = J_ee_lwa_ang - J_base_lwa_ang
  //
  // where dp = p_ee - p_base and skew(dp)*w = dp x w = -(w x dp).
  //
  // Guaranteed properties:
  //   - Joints upstream of both frames (rigid motion)  -> J_rel = 0.
  //   - Joints that do not affect the base frame       -> J_rel = J_ee_abs.
  const Eigen::Vector3d dp = T_ee.translation() - T_base.translation();

  Eigen::MatrixXd J_rel_lwa(6, model_.nv);
  J_rel_lwa.topRows<3>() =
      J_ee_lwa.topRows<3>() - J_base_lwa.topRows<3>() +
      (Eigen::Matrix3d() << 0., -dp.z(), dp.y(), dp.z(), 0., -dp.x(), -dp.y(), dp.x(), 0.)
              .finished() *
          J_base_lwa.bottomRows<3>();
  J_rel_lwa.bottomRows<3>() = J_ee_lwa.bottomRows<3>() - J_base_lwa.bottomRows<3>();

  // Convert to the requested reference frame.
  const pinocchio::SE3 T_rel = T_base.actInv(T_ee);
  const Eigen::Matrix3d& R_rel = T_rel.rotation();

  switch (reference_frame) {
  case pinocchio::LOCAL_WORLD_ALIGNED:
    jacobian = J_rel_lwa;
    break;
  case pinocchio::LOCAL:
    jacobian.topRows<3>() = R_rel.transpose() * J_rel_lwa.topRows<3>();
    jacobian.bottomRows<3>() = R_rel.transpose() * J_rel_lwa.bottomRows<3>();
    break;
  case pinocchio::WORLD: {
    // Shift from EE origin to world origin: v_world = v_lwa - omega x p_ee.
    const Eigen::Vector3d& p = T_ee.translation();
    jacobian.topRows<3>() =
        J_rel_lwa.topRows<3>() -
        (Eigen::Matrix3d() << 0., -p.z(), p.y(), p.z(), 0., -p.x(), -p.y(), p.x(), 0.).finished() *
            J_rel_lwa.bottomRows<3>();
    jacobian.bottomRows<3>() = J_rel_lwa.bottomRows<3>();
    break;
  }
  }
}

void Scene::computeJointJacobians(const Eigen::VectorXd& q) const {
  computeJointJacobians(model_data_, q);
}

void Scene::computeJointJacobians(pinocchio::Data& model_data, const Eigen::VectorXd& q) const {
  pinocchio::computeJointJacobians(model_, model_data, q);
}

tl::expected<pinocchio::FrameIndex, std::string> Scene::getFrameId(const std::string& name) const {
  auto it = frame_map_.find(name);
  if (it == frame_map_.end()) {
    return tl::make_unexpected("Frame name '" + name + "' not found in frame_map_.");
  }
  return it->second;
}

tl::expected<JointGroupInfo, std::string> Scene::getJointGroupInfo(const std::string& name) const {
  auto it = joint_group_info_map_.find(name);
  if (it == joint_group_info_map_.end()) {
    return tl::make_unexpected("Group name '" + name + "' not found in joint_group_info_map_.");
  }
  return it->second;
}

tl::expected<void, std::string> Scene::importSrdf(const std::string& srdf_xml) {
  tinyxml2::XMLDocument doc;
  if (doc.Parse(srdf_xml.c_str()) != tinyxml2::XML_SUCCESS) {
    return tl::make_unexpected("Failed to parse SRDF XML.");
  }
  const tinyxml2::XMLElement* robot = doc.FirstChildElement("robot");
  if (robot == nullptr) {
    return tl::make_unexpected("No <robot> tag found in the SRDF file!");
  }

  for (const tinyxml2::XMLElement* group = robot->FirstChildElement("group"); group != nullptr;
       group = group->NextSiblingElement("group")) {
    const char* name = nullptr;
    if (group->QueryStringAttribute("name", &name) != tinyxml2::XML_SUCCESS) {
      return tl::make_unexpected("Found an invalid group with no name in the SRDF!");
    }
    if (name[0] == '\0') {
      continue;
    }

    std::vector<std::string> joint_names;
    std::vector<std::string> extra_link_names;
    for (const tinyxml2::XMLElement* child = group->FirstChildElement(); child != nullptr;
         child = child->NextSiblingElement()) {
      const std::string elem_name = child->Name();
      if (elem_name == "link") {
        const char* link_name = nullptr;
        if (child->QueryStringAttribute("name", &link_name) != tinyxml2::XML_SUCCESS) {
          return tl::make_unexpected("Group '" + std::string(name) +
                                     "' specifies a link with no name in the SRDF!");
        }
        extra_link_names.emplace_back(link_name);
      } else if (elem_name == "joint") {
        const char* joint_name = nullptr;
        if (child->QueryStringAttribute("name", &joint_name) != tinyxml2::XML_SUCCESS) {
          return tl::make_unexpected("Group '" + std::string(name) +
                                     "' specifies a joint with no name in the SRDF!");
        }
        if (model_.getJointId(joint_name) >= static_cast<size_t>(model_.njoints)) {
          continue;
        }
        joint_names.emplace_back(joint_name);
      } else if (elem_name == "chain") {
        const char* base_link = nullptr;
        if (child->QueryStringAttribute("base_link", &base_link) != tinyxml2::XML_SUCCESS) {
          return tl::make_unexpected("Group '" + std::string(name) +
                                     "' chain specifies no 'base_link' attribute in the SRDF!");
        }
        const char* tip_link = nullptr;
        if (child->QueryStringAttribute("tip_link", &tip_link) != tinyxml2::XML_SUCCESS) {
          return tl::make_unexpected("Group '" + std::string(name) +
                                     "' chain specifies no 'tip_link' attribute in the SRDF!");
        }
        const auto maybe_chain_joints = jointNamesFromChain(model_, base_link, tip_link);
        if (!maybe_chain_joints) {
          return tl::make_unexpected("Group '" + std::string(name) +
                                     "': " + maybe_chain_joints.error());
        }
        joint_names.insert(joint_names.end(), maybe_chain_joints->begin(),
                           maybe_chain_joints->end());
      } else if (elem_name == "group") {
        const char* group_name = nullptr;
        if (child->QueryStringAttribute("name", &group_name) != tinyxml2::XML_SUCCESS) {
          return tl::make_unexpected("Group '" + std::string(name) +
                                     "' specifies a subgroup with no name in the SRDF!");
        }
        const auto maybe_group = getJointGroupInfo(group_name);
        if (!maybe_group) {
          return tl::make_unexpected("Group '" + std::string(name) + "' specifies a subgroup '" +
                                     group_name + "' which has not yet been parsed in the SRDF.");
        }
        joint_names.insert(joint_names.end(), maybe_group->joint_names.begin(),
                           maybe_group->joint_names.end());
        extra_link_names.insert(extra_link_names.end(), maybe_group->link_names.begin(),
                                maybe_group->link_names.end());
      }
    }

    const auto added = addGroup(name, joint_names, extra_link_names);
    if (!added) {
      return tl::make_unexpected("Group '" + std::string(name) + "': " + added.error());
    }
  }

  // Named joint states are parsed after all groups, so a <group_state> may reference a group
  // defined anywhere in the SRDF.
  for (const tinyxml2::XMLElement* group_state = robot->FirstChildElement("group_state");
       group_state != nullptr; group_state = group_state->NextSiblingElement("group_state")) {
    const char* state_name = nullptr;
    const char* group_name = nullptr;
    if (group_state->QueryStringAttribute("name", &state_name) != tinyxml2::XML_SUCCESS ||
        group_state->QueryStringAttribute("group", &group_name) != tinyxml2::XML_SUCCESS) {
      return tl::make_unexpected(
          "Found a group_state with no 'name' or 'group' attribute in the SRDF!");
    }
    const std::string state_label =
        "group_state '" + std::string(state_name) + "' for group '" + group_name + "'";

    std::map<std::string, std::vector<double>> positions;
    std::string skip_reason;
    for (const tinyxml2::XMLElement* joint = group_state->FirstChildElement("joint");
         joint != nullptr; joint = joint->NextSiblingElement("joint")) {
      const char* joint_name = nullptr;
      const char* value_str = nullptr;
      if (joint->QueryStringAttribute("name", &joint_name) != tinyxml2::XML_SUCCESS ||
          joint->QueryStringAttribute("value", &value_str) != tinyxml2::XML_SUCCESS) {
        return tl::make_unexpected("SRDF " + state_label +
                                   " specifies a joint with no 'name' or 'value' attribute!");
      }

      // Joints missing from the model are skipped, matching how <group> parsing treats them.
      if (model_.getJointId(joint_name) >= static_cast<size_t>(model_.njoints)) {
        continue;
      }

      std::istringstream value_stream(value_str);
      std::vector<double> values;
      double value = 0.0;
      while (value_stream >> value) {
        values.push_back(value);
      }
      if (!value_stream.eof()) {
        skip_reason =
            "joint '" + std::string(joint_name) + "' has a non-numeric value '" + value_str + "'";
        break;
      }
      positions[joint_name] = std::move(values);
    }

    if (skip_reason.empty()) {
      const auto added = addNamedJointState(group_name, state_name, positions);
      if (!added) {
        skip_reason = added.error();
      }
    }
    if (!skip_reason.empty()) {
      std::cout << "Warning: skipping SRDF " << state_label << ": " << skip_reason << std::endl;
    }
  }

  try {
    pinocchio::srdf::removeCollisionPairsFromXML(model_, collision_model_, srdf_xml);
  } catch (const std::exception& e) {
    return tl::make_unexpected(std::string(e.what()));
  }

  refreshCollisionData();
  return {};
}

tl::expected<void, std::string> Scene::addGroupFromChain(const std::string& name,
                                                         const std::string& base_link,
                                                         const std::string& tip_link) {
  const auto maybe_joints = jointNamesFromChain(model_, base_link, tip_link);
  if (!maybe_joints) {
    return tl::make_unexpected(maybe_joints.error());
  }
  return addGroup(name, maybe_joints.value());
}

tl::expected<void, std::string>
Scene::addGroupFromGroups(const std::string& name, const std::vector<std::string>& group_names) {
  std::vector<std::string> joint_names;
  std::vector<std::string> extra_link_names;
  for (const auto& group_name : group_names) {
    const auto maybe_group = getJointGroupInfo(group_name);
    if (!maybe_group) {
      return tl::make_unexpected(maybe_group.error());
    }
    joint_names.insert(joint_names.end(), maybe_group->joint_names.begin(),
                       maybe_group->joint_names.end());
    extra_link_names.insert(extra_link_names.end(), maybe_group->link_names.begin(),
                            maybe_group->link_names.end());
  }
  return addGroup(name, joint_names, extra_link_names);
}

tl::expected<void, std::string> Scene::addGroup(const std::string& name,
                                                const std::vector<std::string>& joint_names,
                                                const std::vector<std::string>& extra_link_names) {
  if (name.empty()) {
    return tl::make_unexpected("Cannot replace the default whole-model group.");
  }
  const auto maybe_info = makeJointGroupInfo(model_, joint_names, extra_link_names);
  if (!maybe_info) {
    return tl::make_unexpected(maybe_info.error());
  }
  joint_group_info_map_[name] = maybe_info.value();
  named_joint_states_.erase(name);

  return {};
}

tl::expected<void, std::string> Scene::removeGroup(const std::string& name) {
  if (name.empty()) {
    return tl::make_unexpected("Cannot remove the default whole-model group.");
  }
  if (joint_group_info_map_.erase(name) == 0) {
    return tl::make_unexpected("Group name '" + name + "' not found in joint_group_info_map_.");
  }

  named_joint_states_.erase(name);

  return {};
}

Eigen::VectorXi Scene::getJointPositionIndices(const std::vector<std::string>& joint_names) const {
  std::vector<int> q_indices;
  for (const auto& joint_name : joint_names) {
    if (!joint_info_map_.contains(joint_name)) {
      throw std::invalid_argument("getJointPositionIndices: joint '" + joint_name +
                                  "' not found in the model");
    }
    const auto joint_id = model_.getJointId(joint_name);
    const auto idx_start = model_.idx_qs[joint_id];
    for (int dof = 0; dof < model_.joints[joint_id].nq(); ++dof) {
      q_indices.push_back(idx_start + dof);
    }
  }
  return Eigen::VectorXi::Map(q_indices.data(), q_indices.size());
}

Eigen::VectorXi Scene::getJointVelocityIndices(const std::vector<std::string>& joint_names) const {
  std::vector<int> v_indices;
  for (const auto& joint_name : joint_names) {
    if (!joint_info_map_.contains(joint_name)) {
      throw std::invalid_argument("getJointVelocityIndices: joint '" + joint_name +
                                  "' not found in the model");
    }
    const auto joint_id = model_.getJointId(joint_name);
    const auto idx_start = model_.idx_vs[joint_id];
    for (int dof = 0; dof < model_.joints[joint_id].nv(); ++dof) {
      v_indices.push_back(idx_start + dof);
    }
  }
  return Eigen::VectorXi::Map(v_indices.data(), v_indices.size());
}

tl::expected<EigenVectorPair, std::string>
Scene::getPositionLimitVectors(const std::string& group_name, const bool collapsed) const {
  const auto maybe_joint_group_info = getJointGroupInfo(group_name);
  if (!maybe_joint_group_info) {
    return tl::make_unexpected("Failed to get position limit vectors: " +
                               maybe_joint_group_info.error());
  }
  const auto& joint_group_info = maybe_joint_group_info.value();

  // Initialize all limits as infinity and only set the joint DOFs that are finite.
  const auto num_dofs =
      collapsed ? joint_group_info.nq_collapsed : joint_group_info.q_indices.size();
  Eigen::VectorXd lower_limits =
      Eigen::VectorXd::Constant(num_dofs, -std::numeric_limits<double>::infinity());
  Eigen::VectorXd upper_limits =
      Eigen::VectorXd::Constant(num_dofs, std::numeric_limits<double>::infinity());
  size_t q_idx = 0;
  for (size_t j_idx = 0; j_idx < joint_group_info.joint_names.size(); ++j_idx) {
    const auto& joint_name = joint_group_info.joint_names.at(j_idx);
    const auto maybe_joint_info = getJointInfo(joint_name);
    if (!maybe_joint_info) {
      return tl::make_unexpected("Failed to get position limit vectors: " +
                                 maybe_joint_info.error());
    }
    const auto& joint_info = maybe_joint_info.value();
    if (joint_info.mimic_info) {
      // Mimic joints have nq=0; they do not occupy slots in the configuration vector.
      continue;
    }

    switch (joint_info.type) {
    case JointType::FLOATING:
      // Position limits can be finite, orientation stays unlimited.
      for (int dof = 0; dof < 3; ++dof) {
        if (joint_info.limits.min_position.size() > dof) {
          lower_limits(q_idx + dof) = joint_info.limits.min_position(dof);
        }
        if (joint_info.limits.max_position.size() > dof) {
          upper_limits(q_idx + dof) = joint_info.limits.max_position(dof);
        }
      }
      break;
    case JointType::PLANAR:
      // Position limits can be finite, orientation stays unlimited.
      for (int dof = 0; dof < 2; ++dof) {
        if (joint_info.limits.min_position.size() > dof) {
          lower_limits(q_idx + dof) = joint_info.limits.min_position(dof);
        }
        if (joint_info.limits.max_position.size() > dof) {
          upper_limits(q_idx + dof) = joint_info.limits.max_position(dof);
        }
      }
      break;
    case JointType::CONTINUOUS:
      // Already has infinite limits, no action needed.
      break;
    default:  // Prismatic or revolute.
      if (joint_info.limits.min_position.size() > 0) {
        lower_limits(q_idx) = joint_info.limits.min_position(0);
      }
      if (joint_info.limits.max_position.size() > 0) {
        upper_limits(q_idx) = joint_info.limits.max_position(0);
      }
    }

    q_idx += collapsed ? joint_info.num_velocity_dofs : joint_info.num_position_dofs;
  }
  return std::make_pair(lower_limits, upper_limits);
}

tl::expected<EigenVectorPair, std::string>
Scene::getVelocityLimitVectors(const std::string& group_name) const {
  const auto maybe_joint_group_info = getJointGroupInfo(group_name);
  if (!maybe_joint_group_info) {
    return tl::make_unexpected("Failed to get velocity limit vectors: " +
                               maybe_joint_group_info.error());
  }
  const auto& joint_group_info = maybe_joint_group_info.value();

  // Initialize all limits as infinity and only set the joint DOFs that are finite.
  Eigen::VectorXd lower_limits = Eigen::VectorXd::Constant(
      joint_group_info.v_indices.size(), -std::numeric_limits<double>::infinity());
  Eigen::VectorXd upper_limits = Eigen::VectorXd::Constant(joint_group_info.v_indices.size(),
                                                           std::numeric_limits<double>::infinity());
  size_t v_idx = 0;
  for (size_t j_idx = 0; j_idx < joint_group_info.joint_names.size(); ++j_idx) {
    const auto& joint_name = joint_group_info.joint_names.at(j_idx);
    const auto maybe_joint_info = getJointInfo(joint_name);
    if (!maybe_joint_info) {
      return tl::make_unexpected("Failed to get velocity limit vectors: " +
                                 maybe_joint_info.error());
    }
    const auto& joint_info = maybe_joint_info.value();

    for (size_t dof = 0; dof < joint_info.num_velocity_dofs; ++dof) {
      const auto& max_vel = joint_info.limits.max_velocity(dof);
      lower_limits(v_idx + dof) = -max_vel;
      upper_limits(v_idx + dof) = max_vel;
    }
    v_idx += joint_info.num_velocity_dofs;
  }
  return std::make_pair(lower_limits, upper_limits);
}

tl::expected<EigenVectorPair, std::string>
Scene::getAccelerationLimitVectors(const std::string& group_name) const {
  const auto maybe_joint_group_info = getJointGroupInfo(group_name);
  if (!maybe_joint_group_info) {
    return tl::make_unexpected("Failed to get acceleration limit vectors: " +
                               maybe_joint_group_info.error());
  }
  const auto& joint_group_info = maybe_joint_group_info.value();

  // Initialize all limits as infinity and only set the joint DOFs that are finite.
  Eigen::VectorXd lower_limits = Eigen::VectorXd::Constant(
      joint_group_info.v_indices.size(), -std::numeric_limits<double>::infinity());
  Eigen::VectorXd upper_limits = Eigen::VectorXd::Constant(joint_group_info.v_indices.size(),
                                                           std::numeric_limits<double>::infinity());
  size_t v_idx = 0;
  for (size_t j_idx = 0; j_idx < joint_group_info.joint_names.size(); ++j_idx) {
    const auto& joint_name = joint_group_info.joint_names.at(j_idx);
    const auto maybe_joint_info = getJointInfo(joint_name);
    if (!maybe_joint_info) {
      return tl::make_unexpected("Failed to get acceleration limit vectors: " +
                                 maybe_joint_info.error());
    }
    const auto& joint_info = maybe_joint_info.value();

    for (size_t dof = 0; dof < joint_info.num_velocity_dofs; ++dof) {
      const auto& max_accel = joint_info.limits.max_acceleration(dof);
      lower_limits(v_idx + dof) = -max_accel;
      upper_limits(v_idx + dof) = max_accel;
    }
    v_idx += joint_info.num_velocity_dofs;
  }
  return std::make_pair(lower_limits, upper_limits);
}

tl::expected<EigenVectorPair, std::string>
Scene::getJerkLimitVectors(const std::string& group_name) const {
  const auto maybe_joint_group_info = getJointGroupInfo(group_name);
  if (!maybe_joint_group_info) {
    return tl::make_unexpected("Failed to get jerk limit vectors: " +
                               maybe_joint_group_info.error());
  }
  const auto& joint_group_info = maybe_joint_group_info.value();

  // Initialize all limits as infinity and only set the joint DOFs that are finite.
  Eigen::VectorXd lower_limits = Eigen::VectorXd::Constant(
      joint_group_info.v_indices.size(), -std::numeric_limits<double>::infinity());
  Eigen::VectorXd upper_limits = Eigen::VectorXd::Constant(joint_group_info.v_indices.size(),
                                                           std::numeric_limits<double>::infinity());
  size_t v_idx = 0;
  for (size_t j_idx = 0; j_idx < joint_group_info.joint_names.size(); ++j_idx) {
    const auto& joint_name = joint_group_info.joint_names.at(j_idx);
    const auto maybe_joint_info = getJointInfo(joint_name);
    if (!maybe_joint_info) {
      return tl::make_unexpected("Failed to get jerk limit vectors: " + maybe_joint_info.error());
    }
    const auto& joint_info = maybe_joint_info.value();

    for (size_t dof = 0; dof < joint_info.num_velocity_dofs; ++dof) {
      const auto& max_jerk = joint_info.limits.max_jerk(dof);
      lower_limits(v_idx + dof) = -max_jerk;
      upper_limits(v_idx + dof) = max_jerk;
    }
    v_idx += joint_info.num_velocity_dofs;
  }
  return std::make_pair(lower_limits, upper_limits);
}

tl::expected<pinocchio::GeometryObject, std::string>
Scene::makeGeometryObject(const std::string& name, const std::string& parent_frame,
                          const std::shared_ptr<coal::CollisionGeometry>& geom_ptr,
                          const Eigen::Matrix4d& tform, const Eigen::Vector4d& color) const {
  const auto maybe_parent_frame_id = getFrameId(parent_frame);
  if (!maybe_parent_frame_id) {
    return tl::make_unexpected(maybe_parent_frame_id.error());
  }
  const auto& parent_frame_id = maybe_parent_frame_id.value();
  const auto& frame = model_.frames.at(parent_frame_id);

  pinocchio::GeometryObject geom_obj{name, frame.parentJoint, parent_frame_id,
                                     frame.placement * pinocchio::SE3(tform), geom_ptr};
  geom_obj.meshColor = color;
  return geom_obj;
}

tl::expected<void, std::string>
Scene::addBoxGeometry(const std::string& name, const std::string& parent_frame, const Box& box,
                      const Eigen::Matrix4d& tform, const Eigen::Vector4d& color,
                      const std::vector<std::string>& allowed_collision_bodies) {
  auto geom_obj = makeGeometryObject(name, parent_frame, box.geom_ptr, tform, color);
  if (!geom_obj) {
    return tl::make_unexpected("Failed to add box: " + geom_obj.error());
  }
  return addGeometry(geom_obj.value(), allowed_collision_bodies);
}

tl::expected<void, std::string>
Scene::addSphereGeometry(const std::string& name, const std::string& parent_frame,
                         const Sphere& sphere, const Eigen::Matrix4d& tform,
                         const Eigen::Vector4d& color,
                         const std::vector<std::string>& allowed_collision_bodies) {
  auto geom_obj = makeGeometryObject(name, parent_frame, sphere.geom_ptr, tform, color);
  if (!geom_obj) {
    return tl::make_unexpected("Failed to add sphere: " + geom_obj.error());
  }
  return addGeometry(geom_obj.value(), allowed_collision_bodies);
}

tl::expected<void, std::string>
Scene::addCylinderGeometry(const std::string& name, const std::string& parent_frame,
                           const Cylinder& cylinder, const Eigen::Matrix4d& tform,
                           const Eigen::Vector4d& color,
                           const std::vector<std::string>& allowed_collision_bodies) {
  auto geom_obj = makeGeometryObject(name, parent_frame, cylinder.geom_ptr, tform, color);
  if (!geom_obj) {
    return tl::make_unexpected("Failed to add cylinder: " + geom_obj.error());
  }
  return addGeometry(geom_obj.value(), allowed_collision_bodies);
}

tl::expected<void, std::string>
Scene::addMeshGeometry(const std::string& name, const std::string& parent_frame, const Mesh& mesh,
                       const Eigen::Matrix4d& tform, const Eigen::Vector4d& color,
                       const std::vector<std::string>& allowed_collision_bodies) {
  if (!mesh.geom_ptr) {
    return tl::make_unexpected("Failed to add mesh: mesh geometry is null.");
  }
  auto geom_obj = makeGeometryObject(name, parent_frame, mesh.geom_ptr, tform, color);
  if (!geom_obj) {
    return tl::make_unexpected("Failed to add mesh: " + geom_obj.error());
  }
  return addGeometry(geom_obj.value(), allowed_collision_bodies);
}

tl::expected<void, std::string>
Scene::addOcTreeGeometry(const std::string& name, const std::string& parent_frame,
                         const OcTree& octree, const Eigen::Matrix4d& tform,
                         const Eigen::Vector4d& color,
                         const std::vector<std::string>& allowed_collision_bodies) {
  auto geom_obj = makeGeometryObject(name, parent_frame, octree.geom_ptr, tform, color);
  if (!geom_obj) {
    return tl::make_unexpected("Failed to add octree: " + geom_obj.error());
  }
  return addGeometry(geom_obj.value(), allowed_collision_bodies);
}

tl::expected<void, std::string>
Scene::addGeometry(const pinocchio::GeometryObject& geom_obj,
                   const std::vector<std::string>& allowed_collision_bodies) {
  if (collision_geometry_map_.contains(geom_obj.name)) {
    return tl::make_unexpected("Object '" + geom_obj.name +
                               "' already exists in the scene. Cannot add.");
  }
  if (frame_map_.contains(geom_obj.name)) {
    return tl::make_unexpected("Object '" + geom_obj.name +
                               "' has the same name as a frame in the model. Cannot add.");
  }

  // Resolve the allowed bodies before touching the model, so that an error leaves it unchanged.
  std::unordered_set<pinocchio::GeomIndex> allowed_ids;
  for (const auto& body : allowed_collision_bodies) {
    const auto maybe_ids = getCollisionGeometryIds(body);
    if (!maybe_ids) {
      return tl::make_unexpected("Failed to add '" + geom_obj.name + "': " + maybe_ids.error());
    }
    allowed_ids.insert(maybe_ids->begin(), maybe_ids->end());
  }

  const auto collision_geom_idx = collision_model_.addGeometryObject(geom_obj, model_);
  collision_geometry_map_[geom_obj.name] = collision_geom_idx;

  // Pair the new object with every other geometry, except the allowed ones.
  for (size_t idx = 0; idx < collision_model_.ngeoms; ++idx) {
    if (idx == collision_geom_idx || allowed_ids.contains(idx)) {
      continue;
    }
    collision_model_.addCollisionPair(pinocchio::CollisionPair(idx, collision_geom_idx));
  }

  refreshCollisionData();
  return {};
}

tl::expected<void, std::string> Scene::updateGeometryPlacement(const std::string& name,
                                                               const std::string& parent_frame,
                                                               const Eigen::Matrix4d& tform) {
  auto it = collision_geometry_map_.find(name);
  if (it == collision_geometry_map_.end()) {
    return tl::make_unexpected("Could not find object '" + name + "' to update.");
  }
  if (isObjectAttached(name)) {
    return tl::make_unexpected("Object '" + name +
                               "' is attached. Use reparentAttachedObject to move it.");
  }
  const auto& collision_geom_idx = it->second;

  const auto maybe_parent_frame_id = getFrameId(parent_frame);
  if (!maybe_parent_frame_id) {
    return tl::make_unexpected(maybe_parent_frame_id.error());
  }
  placeGeometry(collision_geom_idx, maybe_parent_frame_id.value(), pinocchio::SE3(tform));
  return {};
}

tl::expected<void, std::string> Scene::removeGeometry(const std::string& name) {
  auto it = collision_geometry_map_.find(name);
  if (it == collision_geometry_map_.end()) {
    return tl::make_unexpected("Could not find object '" + name + "' to remove.");
  }
  if (isObjectAttached(name)) {
    return tl::make_unexpected("Object '" + name + "' is attached. Call detachObject first.");
  }

  // Update all the collision object indices that came after the current object,
  // since Pinocchio shifts them down when an object is removed.
  const auto old_geom_idx = it->second;
  for (auto& [other_name, index] : collision_geometry_map_) {
    if (index > old_geom_idx) {
      --index;
    }
  }

  // The removed object may be an allowed collision body of an attached object, so its recorded
  // pairs are dropped and shifted the same way Pinocchio does for its own collision pairs.
  for (auto& [attached_name, disabled_pairs] : attached_object_pairs_) {
    std::erase_if(disabled_pairs, [old_geom_idx](const pinocchio::CollisionPair& pair) {
      return pair.first == old_geom_idx || pair.second == old_geom_idx;
    });
    for (auto& pair : disabled_pairs) {
      if (pair.first > old_geom_idx) {
        --pair.first;
      }
      if (pair.second > old_geom_idx) {
        --pair.second;
      }
    }
  }

  collision_model_.removeGeometryObject(name);
  collision_geometry_map_.erase(name);
  collision_margin_overrides_.erase(collision_margin_overrides_.begin() + old_geom_idx);
  refreshCollisionData();
  return {};
}

tl::expected<void, std::string>
Scene::attachObject(const std::string& object_name, const std::string& parent_frame,
                    const std::vector<std::string>& allowed_collision_bodies,
                    const std::optional<Eigen::Matrix4d>& tform) {
  if (isObjectAttached(object_name)) {
    return tl::make_unexpected("Object '" + object_name +
                               "' is already attached. Use reparentAttachedObject to move it.");
  }
  return setAttachment(object_name, parent_frame, allowed_collision_bodies, tform);
}

tl::expected<void, std::string> Scene::detachObject(const std::string& object_name) {
  auto it = attached_object_pairs_.find(object_name);
  if (it == attached_object_pairs_.end()) {
    return tl::make_unexpected("Object '" + object_name + "' is not attached. Cannot detach.");
  }

  const auto geom_idx = collision_geometry_map_.at(object_name);
  const auto universe_id = model_.getFrameId("universe");
  placeGeometry(geom_idx, universe_id, getGeometryPlacementInFrame(geom_idx, universe_id));
  setCollisionPairs(it->second, true);
  attached_object_pairs_.erase(it);
  refreshCollisionData();
  return {};
}

tl::expected<void, std::string>
Scene::reparentAttachedObject(const std::string& object_name, const std::string& parent_frame,
                              const std::vector<std::string>& allowed_collision_bodies,
                              const std::optional<Eigen::Matrix4d>& tform) {
  if (!isObjectAttached(object_name)) {
    return tl::make_unexpected("Object '" + object_name + "' is not attached. Cannot reparent.");
  }
  return setAttachment(object_name, parent_frame, allowed_collision_bodies, tform);
}

tl::expected<void, std::string>
Scene::setAttachment(const std::string& object_name, const std::string& parent_frame,
                     const std::vector<std::string>& allowed_collision_bodies,
                     const std::optional<Eigen::Matrix4d>& tform) {
  auto it = collision_geometry_map_.find(object_name);
  if (it == collision_geometry_map_.end()) {
    return tl::make_unexpected("Could not find object '" + object_name + "' to attach.");
  }
  const auto geom_idx = it->second;

  const auto maybe_parent_frame_id = getFrameId(parent_frame);
  if (!maybe_parent_frame_id) {
    return tl::make_unexpected("Could not attach object '" + object_name +
                               "': " + maybe_parent_frame_id.error());
  }
  const auto parent_frame_id = maybe_parent_frame_id.value();

  // Resolve every body before modifying anything, so a bad name leaves the scene unchanged.
  std::vector<std::pair<std::string, std::string>> body_pairs = {{object_name, parent_frame}};
  for (const auto& body : allowed_collision_bodies) {
    body_pairs.emplace_back(object_name, body);
  }
  const auto maybe_pairs = getCollisionPairs(body_pairs);
  if (!maybe_pairs) {
    return tl::make_unexpected("Could not attach object '" + object_name +
                               "': " + maybe_pairs.error());
  }

  const auto frame_T_object =
      tform ? pinocchio::SE3(*tform) : getGeometryPlacementInFrame(geom_idx, parent_frame_id);

  // Restore any previous attachment's pairs first, so pairs shared with the new attachment are
  // still recorded below.
  auto& disabled_pairs = attached_object_pairs_[object_name];
  setCollisionPairs(disabled_pairs, true);
  disabled_pairs.clear();
  for (const auto& pair : maybe_pairs.value()) {
    if (collision_model_.existCollisionPair(pair)) {
      collision_model_.removeCollisionPair(pair);
      disabled_pairs.push_back(pair);
    }
  }

  placeGeometry(geom_idx, parent_frame_id, frame_T_object);
  refreshCollisionData();
  return {};
}

void Scene::placeGeometry(pinocchio::GeomIndex geom_idx, pinocchio::FrameIndex frame_id,
                          const pinocchio::SE3& frame_T_geom) {
  const auto& frame = model_.frames.at(frame_id);
  auto& collision_geom = collision_model_.geometryObjects.at(geom_idx);
  collision_geom.parentFrame = frame_id;
  collision_geom.parentJoint = frame.parentJoint;
  collision_geom.placement = frame.placement * frame_T_geom;
}

pinocchio::SE3 Scene::getGeometryPlacementInFrame(pinocchio::GeomIndex geom_idx,
                                                  pinocchio::FrameIndex frame_id) const {
  pinocchio::forwardKinematics(model_, model_data_, cur_state_.positions);
  pinocchio::updateFramePlacement(model_, model_data_, frame_id);
  const auto& collision_geom = collision_model_.geometryObjects.at(geom_idx);
  const auto world_T_geom =
      model_data_.oMi.at(collision_geom.parentJoint) * collision_geom.placement;
  return model_data_.oMf.at(frame_id).actInv(world_T_geom);
}

tl::expected<std::vector<pinocchio::GeomIndex>, std::string>
Scene::getCollisionGeometryIds(const std::string& body) {
  // First look for the body in the list of external collision geometries.
  auto it = collision_geometry_map_.find(body);
  if (it != collision_geometry_map_.end()) {
    return std::vector<pinocchio::GeomIndex>{it->second};
  }

  // Otherwise, look through the Pinocchio model itself.
  const auto maybe_body_frame_id = getFrameId(body);
  if (!maybe_body_frame_id) {
    return tl::make_unexpected("Could not get collision geometry IDs: " +
                               maybe_body_frame_id.error());
  }
  const auto& body_frame_id = maybe_body_frame_id.value();

  std::vector<pinocchio::GeomIndex> collision_geom_ids;
  for (size_t idx = 0; idx < static_cast<size_t>(collision_model_.ngeoms); ++idx) {
    if (collision_model_.geometryObjects.at(idx).parentFrame == body_frame_id) {
      collision_geom_ids.push_back(idx);
    }
  }
  return collision_geom_ids;
}

tl::expected<void, std::string> Scene::setCollisions(const std::string& body1,
                                                     const std::string& body2, const bool enable) {
  return setCollisions({{body1, body2}}, enable);
}

tl::expected<void, std::string>
Scene::setCollisions(const std::vector<std::pair<std::string, std::string>>& pairs,
                     const bool enable) {
  // Resolve every pair before modifying anything, so a bad name leaves the scene unchanged.
  const auto maybe_pairs = getCollisionPairs(pairs);
  if (!maybe_pairs) {
    return tl::make_unexpected("Could not set collisions: " + maybe_pairs.error());
  }
  setCollisionPairs(maybe_pairs.value(), enable);
  refreshCollisionData();
  return {};
}

tl::expected<std::vector<pinocchio::CollisionPair>, std::string>
Scene::getCollisionPairs(const std::vector<std::pair<std::string, std::string>>& pairs) {
  std::vector<pinocchio::CollisionPair> collision_pairs;
  for (const auto& [body1, body2] : pairs) {
    const auto maybe_body1_collision_geom_ids = getCollisionGeometryIds(body1);
    if (!maybe_body1_collision_geom_ids) {
      return tl::make_unexpected(maybe_body1_collision_geom_ids.error());
    }
    const auto maybe_body2_collision_geom_ids = getCollisionGeometryIds(body2);
    if (!maybe_body2_collision_geom_ids) {
      return tl::make_unexpected(maybe_body2_collision_geom_ids.error());
    }

    for (const auto& body1_id : maybe_body1_collision_geom_ids.value()) {
      for (const auto& body2_id : maybe_body2_collision_geom_ids.value()) {
        if (body1_id == body2_id) {
          continue;  // Pinocchio throws on a self-collision pair.
        }
        collision_pairs.emplace_back(body1_id, body2_id);
      }
    }
  }
  return collision_pairs;
}

void Scene::setCollisionPairs(const std::vector<pinocchio::CollisionPair>& pairs,
                              const bool enable) {
  for (const auto& pair : pairs) {
    if (enable) {
      collision_model_.addCollisionPair(pair);
    } else {
      collision_model_.removeCollisionPair(pair);
    }
  }
}

tl::expected<void, std::string> Scene::allowAdjacentLinkCollisions() {
  std::vector<std::vector<std::string>> links_by_joint(static_cast<size_t>(model_.njoints));
  for (const auto& frame : model_.frames) {
    if (frame.type == pinocchio::BODY) {
      links_by_joint.at(frame.parentJoint).push_back(frame.name);
    }
  }

  std::vector<std::pair<std::string, std::string>> pairs;
  for (int jid = 1; jid < model_.njoints; ++jid) {
    const auto parent_jid = model_.parents.at(jid);
    for (const auto& child_link : links_by_joint.at(jid)) {
      for (const auto& parent_link : links_by_joint.at(parent_jid)) {
        pairs.emplace_back(child_link, parent_link);
      }
    }
  }
  return setCollisions(pairs, false);
}

tl::expected<void, std::string>
Scene::addNamedJointState(const std::string& group_name, const std::string& state_name,
                          const std::map<std::string, std::vector<double>>& positions) {
  const auto maybe_group_info = getJointGroupInfo(group_name);
  if (!maybe_group_info) {
    return tl::make_unexpected("Failed to add named joint state '" + state_name +
                               "': " + maybe_group_info.error());
  }
  const auto& group_info = maybe_group_info.value();

  // Every specified joint must belong to the group.
  const std::unordered_set<std::string> group_joint_names(group_info.joint_names.begin(),
                                                          group_info.joint_names.end());
  for (const auto& [joint_name, _] : positions) {
    if (!group_joint_names.contains(joint_name)) {
      return tl::make_unexpected("Failed to add named joint state '" + state_name + "': Joint '" +
                                 joint_name + "' is not in group '" + group_name + "'.");
    }
  }

  // Fill in the collapsed group positions in group order. Mimic joints have no entry, since their
  // positions follow from the joints they mimic, so any values given for them are ignored.
  Eigen::VectorXd q_collapsed = Eigen::VectorXd::Zero(group_info.nq_collapsed);
  Eigen::Index collapsed_idx = 0;
  std::vector<std::string> missing_joint_names;
  for (const auto& joint_name : group_info.joint_names) {
    const auto maybe_joint_info = getJointInfo(joint_name);
    if (!maybe_joint_info) {
      return tl::make_unexpected("Failed to add named joint state '" + state_name +
                                 "': " + maybe_joint_info.error());
    }
    const auto& joint_info = maybe_joint_info.value();
    if (joint_info.mimic_info) {
      continue;
    }

    switch (joint_info.type) {
    case JointType::REVOLUTE:
    case JointType::PRISMATIC:
    case JointType::CONTINUOUS:
    case JointType::PLANAR:
      break;
    default:
      return tl::make_unexpected("Failed to add named joint state '" + state_name + "': Joint '" +
                                 joint_name +
                                 "' is a floating joint, which named joint states do not support.");
    }

    const auto it = positions.find(joint_name);
    if (it == positions.end()) {
      missing_joint_names.push_back(joint_name);
      collapsed_idx += static_cast<Eigen::Index>(joint_info.num_velocity_dofs);
      continue;
    }

    const auto& values = it->second;
    if (values.size() != joint_info.num_velocity_dofs) {
      return tl::make_unexpected("Failed to add named joint state '" + state_name + "': Joint '" +
                                 joint_name + "' expects " +
                                 std::to_string(joint_info.num_velocity_dofs) + " values, got " +
                                 std::to_string(values.size()) + ".");
    }

    for (size_t dof = 0; dof < values.size(); ++dof) {
      const double position = values[dof];
      const double min_position = joint_info.limits.min_position[dof];
      const double max_position = joint_info.limits.max_position[dof];
      if (!std::isfinite(position) || (!isFreeRotatingDof(joint_info.type, static_cast<int>(dof)) &&
                                       (position < min_position || position > max_position))) {
        return tl::make_unexpected(
            "Failed to add named joint state '" + state_name + "': Position " +
            std::to_string(position) + " for joint '" + joint_name + "' is outside its limits [" +
            std::to_string(min_position) + ", " + std::to_string(max_position) + "].");
      }
      q_collapsed(collapsed_idx) = position;
      ++collapsed_idx;
    }
  }

  if (!missing_joint_names.empty()) {
    std::string missing_list;
    for (const auto& joint_name : missing_joint_names) {
      missing_list += (missing_list.empty() ? "'" : ", '") + joint_name + "'";
    }
    return tl::make_unexpected("Failed to add named joint state '" + state_name +
                               "': Missing positions for joints in group '" + group_name +
                               "': " + missing_list + ".");
  }

  auto q_expanded = expandContinuousJointPositions(*this, group_name, q_collapsed);
  if (!q_expanded) {
    return tl::make_unexpected(q_expanded.error());
  }

  named_joint_states_[group_name][state_name] =
      NamedJointState{.state_name = state_name,
                      .group_name = group_name,
                      .positions = std::move(q_expanded.value())};
  return {};
}

tl::expected<void, std::string> Scene::removeNamedJointState(const std::string& group_name,
                                                             const std::string& state_name) {
  const auto group_it = named_joint_states_.find(group_name);
  if (group_it == named_joint_states_.end()) {
    return tl::make_unexpected("Group name '" + group_name + "' not found.");
  }

  if (group_it->second.erase(state_name) == 0) {
    return tl::make_unexpected("Named joint state '" + state_name + "' not found for '" +
                               group_name + "'.");
  }

  return {};
}

tl::expected<NamedJointState, std::string>
Scene::getNamedJointState(const std::string& group_name, const std::string& state_name) const {
  const auto group_it = named_joint_states_.find(group_name);
  if (group_it == named_joint_states_.end()) {
    return tl::make_unexpected("Group name '" + group_name + "' not found.");
  }

  const auto named_joint_state_it = group_it->second.find(state_name);
  if (named_joint_state_it == group_it->second.end()) {
    return tl::make_unexpected("Named joint state '" + state_name + "' not found for '" +
                               group_name + "'.");
  }

  return named_joint_state_it->second;
}

std::map<std::string, std::vector<std::string>> Scene::getNamedJointStateNames() const {
  std::map<std::string, std::vector<std::string>> names;

  for (auto const& [group, joint_states] : named_joint_states_) {
    if (joint_states.empty()) {
      continue;
    }

    names[group].reserve(joint_states.size());

    for (auto const& [joint_state_name, _] : joint_states) {
      names[group].push_back(joint_state_name);
    }

    std::sort(names[group].begin(), names[group].end());
  }

  return names;
}

tl::expected<Eigen::VectorXd, std::string>
Scene::getNamedJointStatePositions(const std::string& group_name, const std::string& state_name,
                                   const std::optional<Eigen::VectorXd>& q_reference) const {
  const auto maybe_named_joint_state = getNamedJointState(group_name, state_name);
  if (!maybe_named_joint_state) {
    return tl::make_unexpected(maybe_named_joint_state.error());
  }

  const auto& named_joint_state = maybe_named_joint_state.value();

  if (q_reference) {
    if (q_reference->size() != model_.nq) {
      return tl::make_unexpected("q_reference has " + std::to_string(q_reference->size()) +
                                 " entries, expected " + std::to_string(model_.nq) + ".");
    }

    return toFullJointPositions(named_joint_state.group_name, named_joint_state.positions,
                                *q_reference);
  } else {
    return toFullJointPositions(named_joint_state.group_name, named_joint_state.positions);
  }
}

std::ostream& operator<<(std::ostream& os, const Scene& scene) {
  os << "Scene: " << scene.name_ << "\n";
  os << "Joint names: ";
  for (const auto& joint_name : scene.joint_names_) {
    os << joint_name << " ";
  }
  os << "\n";
  os << "Joint information:\n";
  for (const auto& joint_name : scene.joint_names_) {
    const auto& info = scene.joint_info_map_.at(joint_name);
    os << "  " << joint_name << ":\n";
    if (info.mimic_info) {
      os << "    mimics " << info.mimic_info->mimicked_joint_name << "\n";
      os << "    scaling: " << info.mimic_info->scaling;
      os << ", offset: " << info.mimic_info->offset << "\n";
    } else {
      const auto& limits = info.limits;
      os << "    min positions: " << limits.min_position.transpose() << "\n";
      os << "    max positions: " << limits.max_position.transpose() << "\n";
      os << "    max velocity: " << limits.max_velocity.transpose() << "\n";
      os << "    max acceleration: " << limits.max_acceleration.transpose() << "\n";
      os << "    max jerk: " << limits.max_jerk.transpose() << "\n";
    }
  }
  os << "Joint group information:\n";
  for (const auto& [group_name, group_info] : scene.joint_group_info_map_) {
    os << "  [" << group_name << "] " << group_info;
  }
  os << "State:\n";
  os << "  positions: " << scene.cur_state_.positions.transpose() << "\n";
  os << "  velocities: " << scene.cur_state_.velocities.transpose() << "\n";
  os << "  accelerations: " << scene.cur_state_.accelerations.transpose() << "\n";
  return os;
}

}  // namespace roboplan
