#include <roboplan/core/scene_context.hpp>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <limits>
#include <numeric>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/collision/collision.hpp>
#include <pinocchio/collision/distance.hpp>

#include <roboplan/core/scene.hpp>
#include <roboplan/core/scene_utils.hpp>

#include "collision_margins.hpp"

namespace roboplan {

namespace {

/// Tolerance on |normal| - 1 for accepting coal's contact normal as a valid unit vector.
constexpr double kUnitNormalTolerance = 1.0e-6;

// Pinocchio skips disabled pairs without clearing their last collision result.
bool isPairActive(const pinocchio::GeometryModel& model, const pinocchio::GeometryData& data,
                  std::size_t k) {
  const auto& pair = model.collisionPairs[k];
  return data.activeCollisionPairs[k] && !model.geometryObjects[pair.first].disableCollision &&
         !model.geometryObjects[pair.second].disableCollision;
}

}  // namespace

SceneContext::SceneContext(const Scene& scene)
    : scene_(scene), model_(scene.getModel()), collision_model_(scene.getCollisionModel()),
      data_(scene.getModel()), geom_data_(scene.getCollisionModel()),
      q_(scene.getCurrentJointPositions()), geometry_version_(scene.getGeometryVersion()) {
  // Seed pseudorandomly like Scene; call setRngSeed() for reproducibility.
  std::random_device rd;
  rng_gen_ = std::mt19937(rd());

  // Local AABBs live on the coal geometries, which are shared with the Scene and other contexts,
  // so compute_local_aabb is false here on purpose.
  aabb_objects_.reserve(collision_model_.geometryObjects.size());
  for (const auto& geom_obj : collision_model_.geometryObjects) {
    aabb_objects_.emplace_back(geom_obj.geometry, /*compute_local_aabb=*/false);
  }
  for (std::size_t k = 0; k < collision_model_.collisionPairs.size(); ++k) {
    geom_data_.collisionRequests[k].security_margin =
        scene.getCollisionData().collisionRequests[k].security_margin;
  }
  collision_pair_order_.resize(collision_model_.collisionPairs.size());
  std::iota(collision_pair_order_.begin(), collision_pair_order_.end(), 0);
  joint_jacobian_1_ = Eigen::MatrixXd::Zero(6, model_.nv);
  joint_jacobian_2_ = Eigen::MatrixXd::Zero(6, model_.nv);
}

bool SceneContext::isGeometryCurrent() const {
  return geometry_version_ == scene_.getGeometryVersion();
}

void SceneContext::checkGeometryCurrent(const char* what) const {
  if (isGeometryCurrent()) {
    return;
  }
  throw std::runtime_error(
      std::string("SceneContext::") + what +
      " was called after the scene's collision geometry changed. A context snapshots the geometry "
      "it was built from and sizes its own scratch to it, so it cannot answer queries against the "
      "new geometry. Rebuild the context (and any solver holding one) after adding or removing "
      "geometry or changing collision pairs.");
}

tl::expected<void, std::string>
SceneContext::setCollisionMargins(double default_margin,
                                  const std::map<std::string, double>& overrides) {
  checkGeometryCurrent("setCollisionMargins");
  const auto margins = detail::resolveCollisionMargins(scene_, default_margin, overrides);
  if (!margins) {
    return tl::make_unexpected(margins.error());
  }
  detail::applyCollisionMargins(collision_model_, geom_data_, default_margin, *margins);
  return {};
}

bool SceneContext::hasCollisions(const Eigen::VectorXd& q, const bool debug) const {
  checkGeometryCurrent("hasCollisions");
  if (!debug) {
    // A flat loop over the pairs, culled by world AABB overlap. With relatively few geometries in a
    // robot scene, this beats maintaining an AABB tree using Pinocchio's broadphase manager.
    updateWorldAABBs(q);
    const auto& pairs = collision_model_.collisionPairs;
    for (auto it = collision_pair_order_.begin(); it != collision_pair_order_.end(); ++it) {
      const auto k = *it;
      const auto& pair = pairs[k];
      if (!isPairActive(collision_model_, geom_data_, k)) {
        continue;
      }
      // Use the narrow phase's request. Coal's break distance keeps borderline pairs
      // even if rounding makes the AABB gap slightly larger than the margin.
      const auto& a = aabb_objects_[pair.first].getAABB();
      const auto& b = aabb_objects_[pair.second].getAABB();
      const auto& request = geom_data_.collisionRequests[k];
      coal::CoalScalar squared_distance_lower_bound;
      if (!a.overlap(b, request, squared_distance_lower_bound)) {
        continue;
      }
      if (pinocchio::computeCollision(collision_model_, geom_data_, k)) {
        // The pair that just collided is the likeliest to collide next, so check it first.
        std::rotate(collision_pair_order_.begin(), it, it + 1);
        return true;
      }
    }
    return false;
  }
  const auto pairs = getCollidingPairs(q);
  for (const auto& pair : pairs) {
    std::cout << "Collision detected between " << collidingPairToString(pair) << std::endl;
  }
  return !pairs.empty();
}

std::vector<std::pair<std::string, std::string>>
SceneContext::getCollidingPairs(const Eigen::VectorXd& q) const {
  checkGeometryCurrent("getCollidingPairs");
  pinocchio::computeCollisions(model_, data_, collision_model_, geom_data_, q,
                               /*stop_at_first_collision=*/false);

  // Several geometry pairs can join the same two bodies, in either order: sorting the names of
  // each pair lets the set merge them.
  std::set<std::pair<std::string, std::string>> pairs;
  for (size_t k = 0; k < collision_model_.collisionPairs.size(); ++k) {
    if (geom_data_.collisionResults.at(k).isCollision() &&
        isPairActive(collision_model_, geom_data_, k)) {
      const auto& cp = collision_model_.collisionPairs.at(k);
      const auto [body1, body2] = std::minmax(detail::collisionBodyName(scene_, cp.first),
                                              detail::collisionBodyName(scene_, cp.second));
      pairs.emplace(body1, body2);
    }
  }
  return {pairs.begin(), pairs.end()};
}

void SceneContext::updateWorldAABBs(const Eigen::VectorXd& q) const {
  pinocchio::updateGeometryPlacements(model_, data_, collision_model_, geom_data_, q);
  for (std::size_t i = 0; i < aabb_objects_.size(); ++i) {
    const auto& world_T_geom = geom_data_.oMg[i];
    aabb_objects_[i].setTransform(world_T_geom.rotation(), world_T_geom.translation());
    aabb_objects_[i].computeAABB();
  }
}

void SceneContext::computeDistances(const Eigen::VectorXd& q,
                                    std::optional<double> broadphase_margin) const {
  checkGeometryCurrent("computeDistances");

  // Without a margin there is nothing to cull: fall back to the exact all-pairs sweep.
  if (!broadphase_margin.has_value()) {
    pinocchio::computeDistances(model_, data_, collision_model_, geom_data_, q);
    return;
  }
  const double margin = *broadphase_margin;

  updateWorldAABBs(q);

  // For each active pair, use the AABB gap (a lower bound on the true distance) to decide whether
  // the exact narrow-phase distance is worth computing.
  const auto& pairs = collision_model_.collisionPairs;
  for (std::size_t k = 0; k < pairs.size(); ++k) {
    auto& result = geom_data_.distanceResults[k];
    if (!geom_data_.activeCollisionPairs[k]) {
      result.min_distance = std::numeric_limits<double>::infinity();
      continue;
    }

    const auto& pair = pairs[k];
    const double aabb_gap =
        aabb_objects_[pair.first].getAABB().distance(aabb_objects_[pair.second].getAABB());
    if (aabb_gap > margin) {
      // Provably farther than the margin: skip GJK/EPA. Record the (looser) lower bound as the
      // distance and collapse the witness points so any Jacobian built from them is a zero row.
      result.min_distance = aabb_gap;
      result.nearest_points[0].setZero();
      result.nearest_points[1].setZero();
      result.normal.setZero();
    } else {
      pinocchio::computeDistance(collision_model_, geom_data_, k);
    }
  }
}

void SceneContext::computeJointJacobians(const Eigen::VectorXd& q) const {
  scene_.computeJointJacobians(data_, q);
}

void SceneContext::computeDistanceJacobian(std::size_t pair_index,
                                           Eigen::Ref<Eigen::RowVectorXd> jacobian) const {
  checkGeometryCurrent("computeDistanceJacobian");
  const auto& pairs = collision_model_.collisionPairs;
  if (pair_index >= pairs.size()) {
    throw std::invalid_argument("SceneContext::computeDistanceJacobian: pair index " +
                                std::to_string(pair_index) + " is out of range (" +
                                std::to_string(pairs.size()) + " collision pairs).");
  }
  if (jacobian.size() != model_.nv) {
    throw std::invalid_argument("SceneContext::computeDistanceJacobian: expected a row of " +
                                std::to_string(model_.nv) + " entries (model.nv), got " +
                                std::to_string(jacobian.size()) + ".");
  }
  jacobian.setZero();
  if (!geom_data_.activeCollisionPairs[pair_index]) {
    return;
  }

  const auto& pair = pairs[pair_index];
  const auto& geom_obj_1 = collision_model_.geometryObjects[pair.first];
  const auto& geom_obj_2 = collision_model_.geometryObjects[pair.second];
  const auto& result = geom_data_.distanceResults[pair_index];
  const Eigen::Vector3d& witness_point_1 = result.nearest_points[0];
  const Eigen::Vector3d& witness_point_2 = result.nearest_points[1];

  // Direction that increases the distance. Use coal's normal when valid, since it handles
  // penetration; mesh-mesh pairs don't set it, so fall back to the witness point difference.
  Eigen::Vector3d u;
  const bool mesh_mesh = geom_obj_1.geometry->getObjectType() == coal::OT_BVH &&
                         geom_obj_2.geometry->getObjectType() == coal::OT_BVH;
  if (!mesh_mesh && result.normal.allFinite() &&
      std::abs(result.normal.norm() - 1.0) < kUnitNormalTolerance) {
    u = -result.normal;
  } else {
    u = witness_point_1 - witness_point_2;
    const double norm = u.norm();
    if (!(norm >= std::numeric_limits<double>::epsilon())) {
      return;  // Undefined when the witness points coincide.
    }
    u /= norm;
    if (result.min_distance < 0.0) {
      u = -u;
    }
  }

  // Lever arms from each parent joint to its witness point.
  const auto joint_1 = geom_obj_1.parentJoint;
  const auto joint_2 = geom_obj_2.parentJoint;
  const Eigen::Vector3d r1 = witness_point_1 - data_.oMi[joint_1].translation();
  const Eigen::Vector3d r2 = witness_point_2 - data_.oMi[joint_2].translation();

  joint_jacobian_1_.setZero();
  joint_jacobian_2_.setZero();
  pinocchio::getJointJacobian(model_, data_, joint_1,
                              pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, joint_jacobian_1_);
  pinocchio::getJointJacobian(model_, data_, joint_2,
                              pinocchio::ReferenceFrame::LOCAL_WORLD_ALIGNED, joint_jacobian_2_);

  // Project the relative velocity of the witness points (linear + angular x lever arm) onto u.
  jacobian.noalias() = u.transpose() * joint_jacobian_1_.topRows<3>();
  jacobian.noalias() += r1.cross(u).transpose() * joint_jacobian_1_.bottomRows<3>();
  jacobian.noalias() -= u.transpose() * joint_jacobian_2_.topRows<3>();
  jacobian.noalias() -= r2.cross(u).transpose() * joint_jacobian_2_.bottomRows<3>();

  // Coal can return non-finite values in degenerate cases.
  jacobian = jacobian.unaryExpr([](double x) { return std::isfinite(x) ? x : 0.0; });
}

void SceneContext::updateFramePlacements(const Eigen::VectorXd& q) const {
  pinocchio::forwardKinematics(model_, data_, q);
  pinocchio::updateFramePlacements(model_, data_);
}

Eigen::Matrix4d SceneContext::forwardKinematics(const Eigen::VectorXd& q,
                                                const std::string& frame_name,
                                                const std::string& base_frame) const {
  return scene_.forwardKinematics(data_, q, frame_name, base_frame);
}

void SceneContext::computeFrameJacobian(const Eigen::VectorXd& q, pinocchio::FrameIndex frame_id,
                                        pinocchio::ReferenceFrame reference_frame,
                                        Eigen::Ref<Eigen::MatrixXd> jacobian) const {
  scene_.computeFrameJacobian(data_, q, frame_id, reference_frame, jacobian);
}

void SceneContext::computeRelativeFrameJacobian(const Eigen::VectorXd& q,
                                                pinocchio::FrameIndex frame_id,
                                                const std::string& base_frame,
                                                pinocchio::ReferenceFrame reference_frame,
                                                Eigen::Ref<Eigen::MatrixXd> jacobian) const {
  scene_.computeRelativeFrameJacobian(data_, q, frame_id, base_frame, reference_frame, jacobian);
}

void SceneContext::setRngSeed(unsigned int seed) { rng_gen_ = std::mt19937(seed); }

Eigen::VectorXd SceneContext::randomPositions() { return scene_.randomPositions(rng_gen_); }

void SceneContext::randomizeJointPositions(const std::vector<std::string>& joint_names,
                                           Eigen::VectorXd& q) {
  scene_.randomizeJointPositions(rng_gen_, joint_names, q);
}

std::optional<Eigen::VectorXd> SceneContext::randomCollisionFreePositions(size_t max_samples) {
  return randomCollisionFreePositions(scene_.getJointNamesWithMimics(),
                                      Eigen::VectorXd::Zero(model_.nq), max_samples);
}

std::optional<Eigen::VectorXd>
SceneContext::randomCollisionFreePositions(const std::vector<std::string>& joint_names,
                                           const Eigen::VectorXd& q_reference, size_t max_samples) {
  if (q_reference.size() != model_.nq) {
    throw std::invalid_argument(
        "SceneContext::randomCollisionFreePositions: expected " + std::to_string(model_.nq) +
        " configuration values (model.nq), got " + std::to_string(q_reference.size()) + ".");
  }
  Eigen::VectorXd positions = q_reference;
  for (size_t idx = 0; idx < max_samples; ++idx) {
    scene_.randomizeJointPositions(rng_gen_, joint_names, positions);
    if (!hasCollisions(positions)) {
      return positions;
    }
  }
  return std::nullopt;
}

void SceneContext::setJointPositions(const Eigen::VectorXd& q) {
  if (q.size() != model_.nq) {
    throw std::invalid_argument(
        "SceneContext::setJointPositions: expected " + std::to_string(model_.nq) +
        " configuration values (model.nq), got " + std::to_string(q.size()) + ".");
  }
  q_ = q;
}

Eigen::VectorXd SceneContext::toFullJointPositions(const std::string& group_name,
                                                   const Eigen::VectorXd& q) const {
  return scene_.toFullJointPositions(group_name, q, q_);
}

}  // namespace roboplan
