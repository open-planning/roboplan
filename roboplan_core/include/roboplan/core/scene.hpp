#pragma once

#include <filesystem>
#include <iostream>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/geometry.hpp>
#include <pinocchio/algorithm/joint-configuration.hpp>
#include <pinocchio/collision/broadphase-manager.hpp>
#include <pinocchio/fwd.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/geometry.hpp>
#include <pinocchio/multibody/model.hpp>
#include <tl/expected.hpp>
#include <yaml-cpp/yaml.h>

#include <roboplan/core/geometry_wrappers.hpp>
#include <roboplan/core/types.hpp>

#include <coal/broadphase/broadphase_dynamic_AABB_tree.h>

namespace roboplan {

/// @brief Pinocchio model and collision geometry used to construct a Scene.
struct PinocchioSceneDescription {
  pinocchio::Model model;
  pinocchio::GeometryModel collision_model;
};

/// @brief Reads a text file from disk.
std::string loadTextFile(const std::filesystem::path& path);

/// @brief Loads a joint-limits config from disk.
YAML::Node loadJointLimitsConfig(const std::filesystem::path& path);

/// @brief Builds a Pinocchio model and collision geometry from URDF XML.
/// @param urdf_xml The URDF XML contents.
/// @param package_paths Directories used to resolve `package://` mesh paths.
PinocchioSceneDescription
loadUrdfSceneDescriptionFromXml(const std::string& urdf_xml,
                                const std::vector<std::filesystem::path>& package_paths = {});

/// @brief Loads a URDF from disk and builds a Pinocchio model and collision geometry.
/// @param urdf_path Path to the URDF file.
/// @param package_paths Directories used to resolve `package://` mesh paths.
PinocchioSceneDescription
loadUrdfSceneDescription(const std::filesystem::path& urdf_path,
                         const std::vector<std::filesystem::path>& package_paths = {});

/// @brief Loads an MJCF model and its collision geometry from disk.
PinocchioSceneDescription loadMjcfModel(const std::filesystem::path& mjcf_path);

/// @brief Formats a body pair, such as one returned by Scene::getCollidingPairs(), for printing.
/// @param pair The two body names.
/// @return The pair as "body1 <-> body2".
std::string collidingPairToString(const std::pair<std::string, std::string>& pair);

/// @brief Primary scene representation for planning and control.
///
/// @par Thread safety
/// A Scene splits into three kinds of state, and only the first is safe to share:
///
/// 1. The robot kinematics and geometry (`getModel()`, the collision geometry, the frame / joint
///    lookups) is immutable once the constructor returns. Every query that reads only these --
///    `configurationDistance`, `interpolate`, `integrate`, `difference`, `isValidConfiguration`,
///    `clampToValidConfiguration`, `validateReferencePositions`, `toFullJointPositions` (with
///    `q_reference`), `getFrameId`, `getJointInfo`, and the limit getters -- is safe to call
///    concurrently on one Scene.
///
/// 2. Per-query scratch (`model_data_`, `collision_model_data_`, `broadphase_manager_`). The
///    methods that write it are marked `const` for convenience, but they are *not* safe to call
///    concurrently. Each thread should own a SceneContext, which holds private copies of that
///    scratch over this Scene's immutable description, and call the equivalent methods there.
///
/// 3. Mutable bookkeeping (`setJointPositions`, `setRngSeed`, geometry mutators, `importSrdf`,
///    `importJointLimitsFromConfig`, named joint state mutators, and the group mutators). These are
///    for single-threaded setup and interactive use. Library code must not write them while other
///    threads are querying, and must not read `getCurrentJointPositions()` in the middle of an
///    algorithm.
///
/// For items 2. and 3., use a SceneContext when you need thread safety.
class Scene {
public:
  /// @brief Builds a scene from a Pinocchio model and collision geometry.
  /// @details Planner configuration such as joint groups, disabled collision pairs, and YAML
  /// joint-limit overrides is applied afterwards with `importSrdf`, `importJointLimitsFromConfig`,
  /// or the `addGroup*` methods.
  Scene(const std::string& name, const PinocchioSceneDescription& description);

  // Non-copyable and non-movable: `broadphase_manager_` caches raw pointers to this Scene's
  // `model_` and `collision_model_data_`, so a copy or move would collide against the *original*
  // Scene's data. Share a Scene with `std::shared_ptr<Scene>` and give each thread a SceneContext.
  // See `clone` for a way of deep-copying the scene.
  Scene& operator=(const Scene&) = delete;
  Scene(Scene&&) = delete;
  Scene& operator=(Scene&&) = delete;

  /// @brief Creates an independent copy of this scene with a new name.
  /// @details Copies the scene data. Collision and per-query information like Pinocchio
  /// data and the broadphase manager is rebuilt for the new scene. Collision geometry
  /// shapes (meshes, octrees) are shared between the two scenes. The clone's RNG is not re-seeded.
  /// @param name The name of the new scene. If not set, the clone keeps this scene's name.
  /// @return The cloned scene.
  std::unique_ptr<Scene> clone(const std::optional<std::string>& name = std::nullopt) const;

  /// @brief Gets the scene's name.
  /// @return The scene name.
  const std::string& getName() const { return name_; };

  /// @brief Gets the scene's internal Pinocchio model.
  /// @return The Pinocchio model.
  const pinocchio::Model& getModel() const { return model_; };

  /// @brief Gets the scene's internal Pinocchio data (read-only).
  /// @return The Pinocchio data.
  const pinocchio::Data& getData() const { return model_data_; };

  /// @brief Gets the scene's internal Pinocchio collision model.
  /// @return The Pinocchio collision (geometry) model.
  const pinocchio::GeometryModel& getCollisionModel() const { return collision_model_; };

  /// @brief Gets the scene's internal Pinocchio collision (geometry) data.
  /// @details The data is shared with the scene; computations such as
  /// hasCollisions() and computeCollisionDistances() write into this data.
  /// @return The Pinocchio collision (geometry) data.
  const pinocchio::GeometryData& getCollisionData() const { return collision_model_data_; };

  /// @brief Updates geometry placements and computes distance results for all
  /// active collision pairs at the specified joint configuration.
  /// @details After this call, distances are available via
  /// getCollisionData().distanceResults.
  /// @note Writes the Scene's shared scratch; not safe to call concurrently. Use
  /// SceneContext::computeDistances instead.
  /// @param q The joint configuration at which to compute the distances.
  void computeCollisionDistances(const Eigen::VectorXd& q) const;

  /// @brief A counter that changes whenever geometry is added or removed or collision pairs change.
  /// @return The current geometry version.
  uint64_t getGeometryVersion() const { return geometry_version_; };

  /// @brief Gets the scene's actuated joint names (non-mimic joints only).
  /// @return A vector of joint names.
  const std::vector<std::string>& getJointNames() const { return actuated_joint_names_; };

  /// @brief Gets the scene's full joint names, including mimic joints.
  /// @return A vector of joint names.
  const std::vector<std::string>& getJointNamesWithMimics() const { return joint_names_; };

  /// @brief Gets the information for a specific joint.
  /// @param joint_name The name of the joint.
  /// @return The joint information struct if successful, else a string describing the error.
  tl::expected<JointInfo, std::string> getJointInfo(const std::string& joint_name) const;

  /// @brief Gets the configuration-space distance between two joint configurations.
  /// @param q_start The starting joint positions.
  /// @param q_end The ending joint positions.
  /// @return The configuration-space distance between the two positions.
  double configurationDistance(const Eigen::VectorXd& q_start, const Eigen::VectorXd& q_end) const;

  /// @brief Sets the seed for the random number generator (RNG).
  /// @param seed The seed to set.
  void setRngSeed(unsigned int seed);

  /// @brief Generates random positions for the robot model.
  /// @return The random positions.
  Eigen::VectorXd randomPositions();

  /// @brief Generates random positions using a caller-supplied random number generator.
  /// @details This draws from `rng` rather than the Scene's own generator, so it reads nothing
  /// mutable and any number of threads may call it at once as long as each passes its own.
  /// Prefer SceneContext, which owns an `rng` and calls this for you.
  /// @param rng The random number generator to draw from.
  /// @return The random positions.
  Eigen::VectorXd randomPositions(std::mt19937& rng) const;

  /// @brief Randomizes the positions of the specified joints in-place within a full configuration.
  /// @details Only the degrees of freedom belonging to `joint_names` are overwritten; all other
  /// entries of `q` are left untouched. This avoids allocating a full configuration and sampling
  /// joints outside of a planning group on every call (e.g. in the RRT sampling loop).
  /// @param joint_names The names of the joints to randomize.
  /// @param q The full configuration vector to modify in-place. Must be sized to the model's nq.
  void randomizeJointPositions(const std::vector<std::string>& joint_names, Eigen::VectorXd& q);

  /// @brief Randomizes the given joints in-place using a caller-supplied random number generator.
  /// @details The explicit-scratch overload of the above.
  /// @param rng The random number generator to draw from.
  /// @param joint_names The names of the joints to randomize.
  /// @param q The full configuration vector to modify in-place. Must be sized to the model's nq.
  void randomizeJointPositions(std::mt19937& rng, const std::vector<std::string>& joint_names,
                               Eigen::VectorXd& q) const;

  /// @brief Generates random collision-free positions for the robot model.
  /// @param max_samples The maximum number of samples to attempt.
  /// @return The random positions, if successful, else std::nullopt.
  std::optional<Eigen::VectorXd> randomCollisionFreePositions(size_t max_samples = 1000);

  /// @brief Generates random collision-free positions for a subset of the joints.
  /// @details Only the degrees of freedom belonging to `joint_names` are sampled; all other
  /// entries are taken from `q_reference`. This is useful when an algorithm can only move a
  /// planning group, so joints outside of it must keep their current values.
  /// @param joint_names The names of the joints to randomize.
  /// @param q_reference The full configuration supplying the joints that are not randomized.
  /// @param max_samples The maximum number of samples to attempt.
  /// @return The random positions, if successful, else std::nullopt.
  std::optional<Eigen::VectorXd>
  randomCollisionFreePositions(const std::vector<std::string>& joint_names,
                               const Eigen::VectorXd& q_reference, size_t max_samples = 1000);

  /// @brief Sets the clearance for collision checks on this scene and contexts built from now on.
  /// @details Each call replaces the previous settings. Existing contexts and geometric distance
  /// queries are unaffected. Disabled pairs stay disabled.
  /// @param default_margin Clearance in meters for pairs without overrides. Initially zero.
  /// @param overrides Clearances by body name, as returned by getCollidingPairs(). One override
  /// replaces the default for the pair. If both bodies have overrides, the larger one applies.
  /// @return An error for a non-finite or negative margin or a body without collision geometry.
  tl::expected<void, std::string>
  setCollisionMargins(double default_margin, const std::map<std::string, double>& overrides = {});

  /// @brief Checks collisions at specified joint positions.
  /// @param q The joint positions.
  /// @param debug If true, prints every colliding pair instead of stopping at the first collision.
  /// @return True if there are collisions, else false.
  bool hasCollisions(const Eigen::VectorXd& q, const bool debug = false) const;

  /// @brief Finds every colliding body pair at specified joint positions.
  /// @details Checks all pairs, so this is slower than hasCollisions().
  /// @param q The joint positions.
  /// @return The colliding body pairs, sorted without duplicates. Robot geometry uses its parent
  /// link name. Added objects, MJCF world geometry and geometry without a parent frame use their
  /// own names. The two names in each pair are sorted. Use collidingPairToString() to print a pair.
  std::vector<std::pair<std::string, std::string>>
  getCollidingPairs(const Eigen::VectorXd& q) const;

  /// @brief Checks if the specified joint positions are valid with respect to joint limits.
  /// @param q The joint positions.
  /// @return True if the positions respect joint limits, else false.
  bool isValidConfiguration(const Eigen::VectorXd& q) const;

  /// @brief Clamps the specified joint positions to valid joint limits.
  /// @details Bounded joints are clamped to their position limits, while continuous and planar
  /// rotation representations are renormalized onto the unit circle.
  /// @param q The joint positions.
  /// @return A new vector of joint positions that respects joint limits.
  Eigen::VectorXd clampToValidConfiguration(const Eigen::VectorXd& q) const;

  /// @brief Checks that a full configuration can supply the joints outside a planning group.
  /// @param q_reference The full joint positions.
  /// @return An error if `q_reference` doesn't have the correct size or is outside the joint
  /// limits.
  tl::expected<void, std::string>
  validateReferencePositions(const Eigen::VectorXd& q_reference) const;

  /// @brief Converts partial joint positions to full joint positions.
  /// @details The joints outside `group_name` are filled from the scene's current state; use the
  /// three-argument overload to supply them explicitly instead.
  /// @param group_name The name of the joint group.
  /// @param q The original (partial) joint positions.
  /// @return The full joint positions.
  Eigen::VectorXd toFullJointPositions(const std::string& group_name,
                                       const Eigen::VectorXd& q) const;

  /// @brief Converts partial joint positions to full joint positions against an explicit reference.
  /// @details Reads no Scene state beyond the immutable model, so it is safe to call concurrently.
  /// @param group_name The name of the joint group.
  /// @param q The original (partial) joint positions.
  /// @param q_reference The full configuration supplying the joints outside the group.
  /// @return The full joint positions.
  Eigen::VectorXd toFullJointPositions(const std::string& group_name, const Eigen::VectorXd& q,
                                       const Eigen::VectorXd& q_reference) const;

  /// @brief Converts partial joint velocities to full joint velocities.
  /// @details The joints outside `group_name` are filled from the scene's current state; use the
  /// three-argument overload to supply them explicitly instead.
  /// @param group_name The name of the joint group.
  /// @param v The original (partial) joint velocities.
  /// @return The full joint velocities (size model.nv).
  Eigen::VectorXd toFullJointVelocities(const std::string& group_name,
                                        const Eigen::VectorXd& v) const;

  /// @brief Converts partial joint velocities to full joint velocities against an explicit
  /// reference.
  /// @details Reads no Scene state beyond the immutable model, so it is safe to call concurrently.
  /// @param group_name The name of the joint group.
  /// @param v The original (partial) joint velocities.
  /// @param v_reference The full velocity vector supplying the joints outside the group.
  /// @return The full joint velocities (size model.nv).
  Eigen::VectorXd toFullJointVelocities(const std::string& group_name, const Eigen::VectorXd& v,
                                        const Eigen::VectorXd& v_reference) const;

  /// @brief Interpolates between two joint configurations.
  /// @param q_start The starting joint configuration.
  /// @param q_end The ending joint configuration.
  /// @param fraction The interpolation coefficient, between 0 and 1.
  Eigen::VectorXd interpolate(const Eigen::VectorXd& q_start, const Eigen::VectorXd& q_end,
                              const double fraction) const;

  /// @brief Integrates a velocity vector from a configuration using Lie group operations.
  /// @param q The starting joint configuration (size model.nq).
  /// @param v The velocity / displacement vector to integrate (size model.nv).
  /// @return The resulting joint configuration after integration.
  Eigen::VectorXd integrate(const Eigen::VectorXd& q, const Eigen::VectorXd& v) const;

  /// @brief Computes the difference between two configurations, using Lie group operations.
  /// @param q_start The starting joint configuration (size model.nq).
  /// @param q_end The ending joint configuration (size model.nq).
  /// @return The displacement from `q_start` to `q_end` (size model.nv).
  Eigen::VectorXd difference(const Eigen::VectorXd& q_start, const Eigen::VectorXd& q_end) const;

  /// @brief Calculates forward kinematics for a specific frame.
  /// @param q The joint configuration.
  /// @param frame_name The name of the frame for which to perform forward kinematics.
  /// @param base_frame Optional base frame. If empty, returns the world-frame pose.
  /// @return The 4x4 matrix denoting the transform of the specified frame.
  Eigen::Matrix4d forwardKinematics(const Eigen::VectorXd& q, const std::string& frame_name,
                                    const std::string& base_frame = "") const;

  /// @brief Calculates forward kinematics into a caller-supplied Pinocchio data.
  /// @details This writes `data` rather than the Scene's shared scratch, so it reads nothing
  /// mutable and any number of threads may call it at once as long as each passes its own.
  /// Prefer SceneContext, which owns a `data` and calls this for you.
  /// @param data The Pinocchio data to write.
  /// @param q The joint configuration.
  /// @param frame_name The name of the frame for which to perform forward kinematics.
  /// @param base_frame Optional base frame. If empty, returns the world-frame pose.
  /// @return The 4x4 matrix denoting the transform of the specified frame.
  Eigen::Matrix4d forwardKinematics(pinocchio::Data& data, const Eigen::VectorXd& q,
                                    const std::string& frame_name,
                                    const std::string& base_frame = "") const;

  /// @brief Computes the Jacobian of a frame, expressed in the requested reference frame.
  /// @note Runs forward kinematics at `q`, so no prior kinematics call is needed.
  /// @param q The joint configuration.
  /// @param frame_id The Pinocchio frame ID of the frame.
  /// @param reference_frame The reference frame for the Jacobian output (LOCAL, WORLD, or
  /// LOCAL_WORLD_ALIGNED).
  /// @param jacobian Output matrix to store the Jacobian (must be pre-allocated to 6 x nv).
  void computeFrameJacobian(const Eigen::VectorXd& q, pinocchio::FrameIndex frame_id,
                            pinocchio::ReferenceFrame reference_frame,
                            Eigen::Ref<Eigen::MatrixXd> jacobian) const;

  /// @brief Computes the frame Jacobian into a caller-supplied Pinocchio data.
  /// @details The explicit-scratch overload of the above.
  /// @param data The Pinocchio data to write.
  /// @param q The joint configuration.
  /// @param frame_id The Pinocchio frame ID of the frame.
  /// @param reference_frame The reference frame for the Jacobian output (LOCAL, WORLD, or
  /// LOCAL_WORLD_ALIGNED).
  /// @param jacobian Output matrix to store the Jacobian (must be pre-allocated to 6 x nv).
  void computeFrameJacobian(pinocchio::Data& data, const Eigen::VectorXd& q,
                            pinocchio::FrameIndex frame_id,
                            pinocchio::ReferenceFrame reference_frame,
                            Eigen::Ref<Eigen::MatrixXd> jacobian) const;

  /// @brief Computes the Jacobian of a frame's velocity relative to a (possibly moving) base frame.
  /// @details The relative transform is T_rel = T_base^{-1} * T_ee.
  /// @note Runs forward kinematics at `q`, so no prior kinematics call is needed.
  /// @param q The joint configuration.
  /// @param frame_id The Pinocchio frame ID of the end-effector frame.
  /// @param base_frame The name of the base frame (its ID is looked up internally).
  /// @param reference_frame The reference frame for the Jacobian output. LOCAL is expressed in the
  /// body frame of T_rel; LOCAL_WORLD_ALIGNED is at the T_rel origin with world orientation.
  /// @param jacobian Output matrix to store the Jacobian (must be pre-allocated to 6 x nv).
  void computeRelativeFrameJacobian(const Eigen::VectorXd& q, pinocchio::FrameIndex frame_id,
                                    const std::string& base_frame,
                                    pinocchio::ReferenceFrame reference_frame,
                                    Eigen::Ref<Eigen::MatrixXd> jacobian) const;

  /// @brief Computes the relative frame Jacobian into a caller-supplied Pinocchio data.
  /// @details The explicit-scratch overload of the above.
  /// @param data The Pinocchio data to write.
  /// @param q The joint configuration.
  /// @param frame_id The Pinocchio frame ID of the end-effector frame.
  /// @param base_frame The name of the base frame (its ID is looked up internally).
  /// @param reference_frame The reference frame for the Jacobian output. LOCAL is expressed in the
  /// body frame of T_rel; LOCAL_WORLD_ALIGNED is at the T_rel origin with world orientation.
  /// @param jacobian Output matrix to store the Jacobian (must be pre-allocated to 6 x nv).
  void computeRelativeFrameJacobian(pinocchio::Data& data, const Eigen::VectorXd& q,
                                    pinocchio::FrameIndex frame_id, const std::string& base_frame,
                                    pinocchio::ReferenceFrame reference_frame,
                                    Eigen::Ref<Eigen::MatrixXd> jacobian) const;

  /// @brief Computes the joint Jacobians for every joint at the given configuration.
  /// @details Populates the internal Pinocchio data so that pinocchio::getJointJacobian
  /// can be called for any joint after this. Also runs forward kinematics.
  /// @param q The joint configuration.
  void computeJointJacobians(const Eigen::VectorXd& q) const;

  /// @brief Computes the joint Jacobians into a caller-supplied Pinocchio data.
  /// @details The explicit-scratch overload of the above.
  /// @param data The Pinocchio data to write.
  /// @param q The joint configuration.
  void computeJointJacobians(pinocchio::Data& data, const Eigen::VectorXd& q) const;

  /// @brief Get the Pinocchio model ID of a frame by its name.
  /// @param name The name of the frame to look up.
  /// @return The Pinocchio frame ID if successful, else a string describing the error.
  tl::expected<pinocchio::FrameIndex, std::string> getFrameId(const std::string& name) const;

  /// @brief Get the joint group information of a scene by its name.
  /// @param name The name of the joint group to look up.
  /// @return The joint group information if successful, else a string describing the error.
  tl::expected<JointGroupInfo, std::string> getJointGroupInfo(const std::string& name) const;

  /// @brief Applies groups and disabled collision pairs from an SRDF document.
  /// @details Groups with the same name as an existing non-default group overwrite it. The
  /// default whole-model group is left unchanged. Named joint states are imported from
  /// <group_state> tags. See addNamedJointState for requirements; `<group_state>`s that
  /// don't meet those requirements are skipped with a warning.
  /// @param srdf_xml The SRDF XML contents.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> importSrdf(const std::string& srdf_xml);

  /// @brief Overrides joint limits from a parsed configuration.
  /// @details Position, velocity, acceleration, and jerk limits may each be overridden via a
  /// `joint_limits/<joint_name>` entry, where every limit is a sequence sized to the joint's
  /// number of velocity DOFs. Mimic joints inherit scaled limits from the joints they mimic after
  /// overrides are applied. Position limits for free-rotating DOFs are discarded with a warning
  /// unless given as `.inf` / `-.inf`.
  /// @note This doesn't recalculate the joint limits for named joint states, so after this
  /// operation some named joint states may be outside the new limits.
  /// @param yaml_config The parsed YAML configuration node (may be empty/null).
  void importJointLimitsFromConfig(const YAML::Node& yaml_config);

  /// @brief Adds a joint group defined by a kinematic chain.
  /// @details If this overwrites a group, then the original group's NamedJointStates are cleared.
  /// @param name The name of the group to add. Overwrites an existing group of the same name.
  /// @param base_link The name of the chain's base link.
  /// @param tip_link The name of the chain's tip link.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> addGroupFromChain(const std::string& name,
                                                    const std::string& base_link,
                                                    const std::string& tip_link);

  /// @brief Adds a joint group by concatenating existing groups.
  /// @details If this overwrites a group, then the original group's NamedJointStates are cleared.
  /// @param name The name of the group to add. Overwrites an existing group of the same name.
  /// @param group_names The existing groups to concatenate, in order.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> addGroupFromGroups(const std::string& name,
                                                     const std::vector<std::string>& group_names);

  /// @brief Adds a joint group from an explicit list of joints.
  /// @details If this overwrites a group, then the original group's NamedJointStates are cleared.
  /// @param name The name of the group to add. Overwrites an existing group of the same name.
  /// @param joint_names The joints that make up the group, in order.
  /// @param extra_link_names Additional link names to include besides those driven by the joints.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> addGroup(const std::string& name,
                                           const std::vector<std::string>& joint_names,
                                           const std::vector<std::string>& extra_link_names = {});

  /// @brief Removes a joint group from an explicit list of joints.
  /// @param name The name of the group to remove.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> removeGroup(const std::string& name);

  /// @brief Get the current Pinocchio configuration vector (model.nq).
  /// @details This is the internal planning layout (e.g. continuous joints as [cos, sin]).
  /// Its size may differ from getJointNames().size().
  /// @return The current joint position vector.
  const Eigen::VectorXd& getCurrentJointPositions() const { return cur_state_.positions; }

  /// @brief Get current joint positions for all joints in getJointNamesWithMimics() order.
  /// @details Actuated joints copy values from the Pinocchio configuration; mimic joints use
  /// scaling * mimicked_position + offset per degree of freedom.
  /// @return The joint position vector aligned with getJointNamesWithMimics().
  Eigen::VectorXd getCurrentJointPositionsWithMimics() const;

  /// @brief Set the joint positions for the full robot state.
  /// @param positions The desired joint position vector (size model.nq).
  void setJointPositions(const Eigen::VectorXd& positions);

  /// @brief Get the joint position indices for a set of joint names.
  /// @param joint_names The joint names for which to look up position indices.
  /// @return The corresponding joint position indices.
  /// @throws std::invalid_argument if a name is not a joint in the model.
  Eigen::VectorXi getJointPositionIndices(const std::vector<std::string>& joint_names) const;

  /// @brief Get the joint velocity indices for a set of joint names.
  /// @param joint_names The joint names for which to look up velocity indices.
  /// @return The corresponding joint velocity indices.
  /// @throws std::invalid_argument if a name is not a joint in the model.
  Eigen::VectorXi getJointVelocityIndices(const std::vector<std::string>& joint_names) const;

  /// @brief Get the joint position limit vectors for a specified group.
  /// @param group_name The name of the group. Defaults to the complete robot model.
  /// @param collapsed If true, collapses limits for continuous rotation degrees of freedom into
  /// one value; else, leaves them expanded as two values for cos(theta) and sin(theta).
  /// @return The (lower, upper) limit vectors if successful, else a string describing the error.
  tl::expected<EigenVectorPair, std::string>
  getPositionLimitVectors(const std::string& group_name = "", const bool collapsed = false) const;

  /// @brief Get the joint velocity limit vectors for a specified group.
  /// @param group_name The name of the group. Defaults to the complete robot model.
  /// @return The (lower, upper) limit vectors if successful, else a string describing the error.
  tl::expected<EigenVectorPair, std::string>
  getVelocityLimitVectors(const std::string& group_name = "") const;

  /// @brief Get the joint acceleration limit vectors for a specified group.
  /// @param group_name The name of the group. Defaults to the complete robot model.
  /// @return The (lower, upper) limit vectors if successful, else a string describing the error.
  tl::expected<EigenVectorPair, std::string>
  getAccelerationLimitVectors(const std::string& group_name = "") const;

  /// @brief Get the joint jerk limit vectors for a specified group.
  /// @param group_name The name of the group. Defaults to the complete robot model.
  /// @return The (lower, upper) limit vectors if successful, else a string describing the error.
  tl::expected<EigenVectorPair, std::string>
  getJerkLimitVectors(const std::string& group_name = "") const;

  /// @brief Adds a box geometry to the scene.
  /// @param name The name of the object to add. Must be unique, and not the name of a model frame.
  /// @param parent_frame The name of the parent frame to add the object to.
  /// @param box The box geometry instance to add.
  /// @param tform The transform between the parent frame and the geometry.
  /// @param color The color of the geometry, in RGBA vector format.
  /// @param allowed_collision_bodies Bodies the object is not checked against, as model frame names
  /// or names of added geometries. Fails, leaving the scene unchanged, if a name is unknown.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  addBoxGeometry(const std::string& name, const std::string& parent_frame, const Box& box,
                 const Eigen::Matrix4d& tform, const Eigen::Vector4d& color,
                 const std::vector<std::string>& allowed_collision_bodies = {});

  /// @brief Adds a sphere geometry to the scene.
  /// @param name The name of the object to add. Must be unique, and not the name of a model frame.
  /// @param parent_frame The name of the parent frame to add the object to.
  /// @param sphere The sphere geometry instance to add.
  /// @param tform The transform between the parent frame and the geometry.
  /// @param color The color of the geometry, in RGBA vector format.
  /// @param allowed_collision_bodies Bodies the object is not checked against, as model frame names
  /// or names of added geometries. Fails, leaving the scene unchanged, if a name is unknown.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  addSphereGeometry(const std::string& name, const std::string& parent_frame, const Sphere& sphere,
                    const Eigen::Matrix4d& tform, const Eigen::Vector4d& color,
                    const std::vector<std::string>& allowed_collision_bodies = {});

  /// @brief Adds a cylinder geometry to the scene.
  /// @param name The name of the object to add. Must be unique, and not the name of a model frame.
  /// @param parent_frame The name of the parent frame to add the object to.
  /// @param cylinder The cylinder geometry instance to add.
  /// @param tform The transform between the parent frame and the geometry.
  /// @param color The color of the geometry, in RGBA vector format.
  /// @param allowed_collision_bodies Bodies the object is not checked against, as model frame names
  /// or names of added geometries. Fails, leaving the scene unchanged, if a name is unknown.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  addCylinderGeometry(const std::string& name, const std::string& parent_frame,
                      const Cylinder& cylinder, const Eigen::Matrix4d& tform,
                      const Eigen::Vector4d& color,
                      const std::vector<std::string>& allowed_collision_bodies = {});

  /// @brief Adds a triangle mesh geometry to the scene.
  /// @param name The name of the object to add. Must be unique, and not the name of a model frame.
  /// @param parent_frame The name of the parent frame to add the object to.
  /// @param mesh The mesh geometry instance to add.
  /// @param tform The transform between the parent frame and the geometry.
  /// @param color The color of the geometry, in RGBA vector format.
  /// @param allowed_collision_bodies Bodies the object is not checked against, as model frame names
  /// or names of added geometries. Fails, leaving the scene unchanged, if a name is unknown.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  addMeshGeometry(const std::string& name, const std::string& parent_frame, const Mesh& mesh,
                  const Eigen::Matrix4d& tform, const Eigen::Vector4d& color,
                  const std::vector<std::string>& allowed_collision_bodies = {});

  /// @brief Adds an octree geometry to the scene.
  /// @param name The name of the object to add. Must be unique, and not the name of a model frame.
  /// @param parent_frame The name of the parent frame to add the object to.
  /// @param octree The octree geometry instance to add.
  /// @param tform The transform between the parent frame and the geometry.
  /// @param color The color of the geometry, in RGBA vector format.
  /// @param allowed_collision_bodies Bodies the object is not checked against, as model frame names
  /// or names of added geometries. Fails, leaving the scene unchanged, if a name is unknown.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  addOcTreeGeometry(const std::string& name, const std::string& parent_frame, const OcTree& octree,
                    const Eigen::Matrix4d& tform, const Eigen::Vector4d& color,
                    const std::vector<std::string>& allowed_collision_bodies = {});

  /// @brief Adds a Pinocchio geometry object to the scene.
  /// @details This can be made the sole public entrypoint to add a geometry once
  /// Pinocchio and Coal have working nanobind bindings compatible with this library.
  /// @param geom_obj The geometry object instance to add.
  /// @param allowed_collision_bodies Bodies the object is not checked against, as model frame names
  /// or names of added geometries. Fails, leaving the scene unchanged, if a name is unknown.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  addGeometry(const pinocchio::GeometryObject& geom_obj,
              const std::vector<std::string>& allowed_collision_bodies = {});

  /// @brief Updates the placement of an object geometry in the scene.
  /// @details Fails if the object is attached; use `reparentAttachedObject` instead.
  /// @param name The name of the object to update.
  /// @param parent_frame The parent frame of the transformation.
  /// @param tform The transform between the parent frame and the geometry.
  tl::expected<void, std::string> updateGeometryPlacement(const std::string& name,
                                                          const std::string& parent_frame,
                                                          const Eigen::Matrix4d& tform);

  /// @brief Removes a geometry from the scene.
  /// @details Fails if the object is attached; call `detachObject` first.
  /// @param name The name of the object to remove.
  tl::expected<void, std::string> removeGeometry(const std::string& name);

  /// @brief Attaches an object in the scene to a parent frame.
  /// @details Disables collisions between the object and all geometry objects attached to the
  ///          parent frame, as well as the object and all geometries or frames specified in
  ///          `allowed_collision_bodies`.
  /// Only pairs that were enabled beforehand are disabled, so `detachObject` restores exactly
  /// those. If `tform` is not given, the object keeps its world pose at
  /// `getCurrentJointPositions()`. This changes collision pairs, so it invalidates existing
  /// SceneContexts.
  /// @param object_name The name of the object to attach. Must not already be attached.
  /// @param parent_frame The name of the frame to attach the object to.
  /// @param allowed_collision_bodies Bodies besides the parent frame that the object may collide
  /// with while attached.
  /// @param tform The transform between the parent frame and the object.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  attachObject(const std::string& object_name, const std::string& parent_frame,
               const std::vector<std::string>& allowed_collision_bodies = {},
               const std::optional<Eigen::Matrix4d>& tform = std::nullopt);

  /// @brief Detaches an object from its parent frame, returning it to the world.
  /// @details The object is reparented to the `universe` frame at its world pose at
  /// `getCurrentJointPositions()`, and the collision pairs disabled by `attachObject` are
  /// re-enabled. An object added onto a frame other than `universe` does not return to that frame.
  /// This changes collision pairs, so it invalidates existing SceneContexts.
  /// @param object_name The name of the attached object.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> detachObject(const std::string& object_name);

  /// @brief Moves an attached object to a new parent frame, such as when handing it over.
  /// @details Equivalent to `detachObject` followed by `attachObject`, but the object stays
  /// attached throughout and collision data is rebuilt only once.
  /// @param object_name The name of the attached object.
  /// @param parent_frame The name of the frame to attach the object to.
  /// @param allowed_collision_bodies Bodies besides the parent frame that the object may collide
  /// with while attached.
  /// @param tform The transform between the parent frame and the object.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  reparentAttachedObject(const std::string& object_name, const std::string& parent_frame,
                         const std::vector<std::string>& allowed_collision_bodies = {},
                         const std::optional<Eigen::Matrix4d>& tform = std::nullopt);

  /// @brief Checks whether an object is attached via `attachObject`.
  /// @param object_name The name of the object.
  /// @return True if the object is attached, else false.
  bool isObjectAttached(const std::string& object_name) const {
    return attached_object_pairs_.contains(object_name);
  }

  /// @brief Gets a list of collision geometry IDs corresponding to a specified body.
  /// @details The body name can be a model frame name or the name of a geometry added to the scene.
  /// @param body The name of the body.
  /// @return The collision geometry indices for the body if successful, else a string describing
  /// the error.
  tl::expected<std::vector<pinocchio::GeomIndex>, std::string>
  getCollisionGeometryIds(const std::string& body);

  /// @brief Gets the collision geometry IDs belonging to the robot model itself.
  /// @details That is, the geometries in the scene description given to the constructor, excluding
  /// any objects (boxes, spheres, meshes, octrees, etc.) added afterwards. These IDs are computed
  /// once at construction: added objects always append after the robot's geometries, and only
  /// added objects can be removed (shifting only the indices above the robot's), so they stay
  /// valid for the Scene's lifetime.
  /// @return The collision geometry indices for the robot's own geometry.
  const std::vector<pinocchio::GeomIndex>& getRobotCollisionGeometryIds() const {
    return robot_collision_geometry_ids_;
  }

  /// @brief Sets the allowable collisions for a pair of bodies in the model.
  /// @details The body names can be model frame names or names of geometry added to the scene.
  /// @param body1 The name of the first body.
  /// @param body2 The name of the second body.
  /// @param enable If true, enables the collision; if false, disables it.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> setCollisions(const std::string& body1, const std::string& body2,
                                                const bool enable);

  /// @brief Sets the allowable collisions for many body pairs, rebuilding collision data once.
  /// @param pairs Body name pairs. Names can be model frame names or names of added geometry.
  /// @param enable If true, enables each pair; if false, disables each pair.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  setCollisions(const std::vector<std::pair<std::string, std::string>>& pairs, const bool enable);

  /// @brief Allows collisions between every parent-child link pair in the kinematic tree.
  /// @details Adjacent link geometries usually overlap across joint boundaries and make valid
  /// configurations look like collisions. Call this if you are not using an SRDF to remove those
  /// collision pairs.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string> allowAdjacentLinkCollisions();

  /// @brief Adds a named joint state to a joint group. Overwrites an existing state of the same
  /// name in the group.
  /// @details The positions are stored in the group's Pinocchio layout (ordered like
  /// JointGroupInfo::q_indices, with continuous joints expanded to [cos, sin]). The input map has
  /// the following restrictions:
  ///   1. Every non-mimic joint in the group must be given a position.
  ///   2. Every joint must belong to the group.
  ///   3. Positions given for mimic joints are ignored.
  ///   4. Each joint takes one value per velocity DOF. Positions must be within the joint limits.
  ///   5. Groups containing floating joints are not supported.
  /// @param group_name The name of the joint group the state belongs to. The empty-string all-joint
  /// group is supported.
  /// @param state_name The name of the state to add.
  /// @param positions A map from joint names to joint positions.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  addNamedJointState(const std::string& group_name, const std::string& state_name,
                     const std::map<std::string, std::vector<double>>& positions);

  /// @brief Removes an existing named joint state from the group named by `group_name`.
  /// @param group_name the name of the group to remove the joint state from.
  /// @param state_name the name of the joint state to remove.
  /// @return void if successful, else a string describing the error.
  tl::expected<void, std::string> removeNamedJointState(const std::string& group_name,
                                                        const std::string& state_name);

  /// @brief Returns the NamedJointState struct for an existing named joint state.
  /// @param group_name the name of the group the joint state is associated with.
  /// @param state_name the name of the joint state to return.
  /// @return the named joint state struct if successful, else a string describing the error.
  tl::expected<NamedJointState, std::string>
  getNamedJointState(const std::string& group_name, const std::string& state_name) const;

  /// @brief Returns the names of all the named joint states.
  /// @return a map from the group name to the list of names of named joint states.
  std::map<std::string, std::vector<std::string>> getNamedJointStateNames() const;

  /// @brief Returns the full joint positions for a named joint state.
  /// @param group_name the name of the group the joint state is associated with.
  /// @param state_name the name of the joint state to return.
  /// @param q_reference the reference state to use for filling in the joints not associated with
  /// `group_name`. If not specified, defaults to getCurrentJointPositions().
  /// @return the full joint positions in pinocchio layout with model.nq entries if successful, else
  /// a string describing the error.
  tl::expected<Eigen::VectorXd, std::string> getNamedJointStatePositions(
      const std::string& group_name, const std::string& state_name,
      const std::optional<Eigen::VectorXd>& q_reference = std::nullopt) const;

  /// @brief Prints basic information about the scene.
  friend std::ostream& operator<<(std::ostream& os, const Scene& scene);

private:
  /// @brief Private copy-constructor to support the clone function.
  /// @param other Scene to clone from.
  Scene(const Scene& other) = default;

  void applyMimicJointLimits();

  /// @brief Builds a geometry object attached to a named frame.
  /// @param name The name of the object to add. Must be unique, and not the name of a model frame.
  /// @param parent_frame The name of the parent frame to add the object to.
  /// @param geom_ptr The collision geometry shape.
  /// @param tform The transform between the parent frame and the geometry.
  /// @param color The color of the geometry, in RGBA vector format.
  /// @return The geometry object if successful, else a string describing the error.
  tl::expected<pinocchio::GeometryObject, std::string>
  makeGeometryObject(const std::string& name, const std::string& parent_frame,
                     const std::shared_ptr<coal::CollisionGeometry>& geom_ptr,
                     const Eigen::Matrix4d& tform, const Eigen::Vector4d& color) const;

  /// @brief Resolves body name pairs to collision geometry index pairs, skipping self-pairs.
  /// @param pairs Body name pairs. Names can be model frame names or names of added geometry.
  /// @return The collision pairs if successful, else a string describing the error.
  tl::expected<std::vector<pinocchio::CollisionPair>, std::string>
  getCollisionPairs(const std::vector<std::pair<std::string, std::string>>& pairs);

  /// @brief Enables or disables collision pairs in the collision model, without rebuilding data.
  /// @param pairs The collision geometry index pairs to set.
  /// @param enable If true, enables each pair; if false, disables each pair.
  void setCollisionPairs(const std::vector<pinocchio::CollisionPair>& pairs, const bool enable);

  /// @brief Reassigns collision_model_data_ and rebuilds the broadphase manager to match it.
  void refreshCollisionData();

  /// @brief Places a collision geometry relative to a frame.
  /// @param geom_idx The collision geometry ID of the geometry to place.
  /// @param frame_id The Pinocchio frame ID of the new parent frame.
  /// @param frame_T_geom The transform between the parent frame and the geometry.
  void placeGeometry(pinocchio::GeomIndex geom_idx, pinocchio::FrameIndex frame_id,
                     const pinocchio::SE3& frame_T_geom);

  /// @brief Gets the placement of a collision geometry relative to a frame at the current state.
  /// @param geom_idx The collision geometry ID of the geometry.
  /// @param frame_id The Pinocchio frame ID of the reference frame.
  /// @return The transform between the frame and the geometry.
  pinocchio::SE3 getGeometryPlacementInFrame(pinocchio::GeomIndex geom_idx,
                                             pinocchio::FrameIndex frame_id) const;

  /// @brief Shared implementation of attachObject and reparentAttachedObject.
  /// @param object_name The name of the object to attach.
  /// @param parent_frame The name of the frame to attach the object to.
  /// @param allowed_collision_bodies Bodies besides the parent frame that the object may collide
  /// with while attached.
  /// @param tform The transform between the parent frame and the object. If not set, the object
  /// keeps its current world pose.
  /// @return Void if successful, else a string describing the error.
  tl::expected<void, std::string>
  setAttachment(const std::string& object_name, const std::string& parent_frame,
                const std::vector<std::string>& allowed_collision_bodies,
                const std::optional<Eigen::Matrix4d>& tform);

  /// @brief The name of the scene.
  std::string name_;

  /// @brief The Pinocchio model representing the robot and its environment.
  pinocchio::Model model_;

  /// @brief The default data structure for the underlying Pinocchio model.
  /// @details This won't be thread-safe unless each thread uses its own data.
  mutable pinocchio::Data model_data_;

  /// @brief The Pinocchio collision model representing the robot and its environment.
  pinocchio::GeometryModel collision_model_;

  /// @brief The default data structure for the underlying Pinocchio collision model.
  /// @details This won't be thread-safe unless each thread uses its own data.
  mutable pinocchio::GeometryData collision_model_data_;

  /// @brief Keep overrides by geometry so they survive changes to the collision pairs.
  double default_collision_margin_ = 0.0;
  std::vector<std::optional<double>> collision_margin_overrides_;

  /// @brief Broadphase collision manager type, using a dynamic AABB tree to cull non-overlapping
  /// geometry pairs before narrow-phase collision checking.
  using BroadPhaseManager = pinocchio::BroadPhaseManagerTpl<coal::DynamicAABBTreeCollisionManager>;

  /// @brief Broadphase manager used to accelerate hasCollisions().
  /// @details Caches AABB-tree state and holds pointers into collision_model_ and
  /// collision_model_data_, so it must be rebuilt (see rebuildBroadphaseManager) whenever the
  /// collision geometry or its data is changed. Mutable for the same reason as
  /// collision_model_data_ (updated in place during a const collision query), and not thread-safe
  /// across shared Scenes.
  mutable std::optional<BroadPhaseManager> broadphase_manager_;

  /// @brief (Re)builds broadphase_manager_ from the current collision model and data.
  /// @details Must be called after collision_model_data_ is (re)assigned, since the manager caches
  /// pointers and geometry state derived from it.
  void rebuildBroadphaseManager();

  /// @brief The full list of joint names in the model (including mimic joints).
  std::vector<std::string> joint_names_;

  /// @brief Actuated (non-mimic) joint names in model order.
  std::vector<std::string> actuated_joint_names_;

  /// @brief Map from joint names to their corresponding information.
  std::unordered_map<std::string, JointInfo> joint_info_map_;

  /// @brief Map from joint group names to their corresponding information.
  std::unordered_map<std::string, JointGroupInfo> joint_group_info_map_;

  /// @brief A random number generator for the scene.
  std::mt19937 rng_gen_;

  /// @brief The current state of the model (used to fill in partial states).
  JointConfiguration cur_state_;

  /// @brief Maps each frame name to its respective Pinocchio frame ID.
  std::unordered_map<std::string, pinocchio::FrameIndex> frame_map_;

  /// @brief Maps each added collision geometry to its respective Pinocchio geometry ID.
  std::unordered_map<std::string, pinocchio::GeomIndex> collision_geometry_map_;

  /// @brief Maps each attached object to the collision pairs its attachment disabled.
  /// @details Only pairs that were enabled at attach time are recorded, so detaching never enables
  /// a pair that was disabled beforehand.
  std::unordered_map<std::string, std::vector<pinocchio::CollisionPair>> attached_object_pairs_;

  /// @brief The collision geometry IDs of the robot itself (see getRobotCollisionGeometryIds).
  std::vector<pinocchio::GeomIndex> robot_collision_geometry_ids_;

  /// @brief Named joint states, keyed by group name and then state name.
  std::unordered_map<std::string, std::unordered_map<std::string, NamedJointState>>
      named_joint_states_;

  /// @brief Incremented on every change to the collision geometry, so that SceneContexts
  /// snapshotted from an older version can detect that they are stale.
  uint64_t geometry_version_ = 0;
};

}  // namespace roboplan
