#include <limits>
#include <map>
#include <optional>

#include <nanobind/eigen/dense.h>
#include <nanobind/nanobind.h>
#include <nanobind/stl/filesystem.h>
#include <nanobind/stl/map.h>
#include <nanobind/stl/optional.h>
#include <nanobind/stl/pair.h>
#include <nanobind/stl/shared_ptr.h>
#include <nanobind/stl/string.h>
#include <nanobind/stl/vector.h>

#include <roboplan/core/constraints.hpp>
#include <roboplan/core/path_utils.hpp>
#include <roboplan/core/pose_utils.hpp>
#include <roboplan/core/robot_body_filter.hpp>
#include <roboplan/core/scene.hpp>
#include <roboplan/core/scene_context.hpp>
#include <roboplan/core/scene_utils.hpp>
#include <roboplan/core/types.hpp>

#include <roboplan_bindings/core.hpp>
#include <roboplan_bindings/expected.hpp>

namespace roboplan {

using namespace nanobind::literals;

void init_core_types(nanobind::module_& m) {

  nanobind::class_<JointConfiguration>(m, "JointConfiguration",
                                       "Represents a robot joint configuration.")
      .def(nanobind::init<>())
      .def(nanobind::init<const std::vector<std::string>&, const Eigen::VectorXd&>(),
           "joint_names"_a, "positions"_a)
      .def_rw("joint_names", &JointConfiguration::joint_names, "The names of the joints.")
      .def_rw("positions", &JointConfiguration::positions,
              "The joint positions, in the same order as the names.")
      .def_rw("velocities", &JointConfiguration::velocities,
              "The joint velocities, in the same order as the names.")
      .def_rw("accelerations", &JointConfiguration::accelerations,
              "The joint accelerations, in the same order as the names.");

  nanobind::class_<CartesianConfiguration>(m, "CartesianConfiguration",
                                           "Represents a robot Cartesian configuration.")
      .def(nanobind::init<>())
      .def(nanobind::init<const std::string&, const std::string&, const Eigen::Matrix4d&>(),
           "base_frame"_a, "tip_frame"_a, "tform"_a)
      .def_rw(
          "base_frame", &CartesianConfiguration::base_frame,
          "The name of the base (or reference) frame. An empty frame name means the world frame.")
      .def_rw("tip_frame", &CartesianConfiguration::tip_frame,
              "The name of the tip (or target) frame.")
      .def_rw("tform", &CartesianConfiguration::tform,
              "The transformation matrix from the base to the tip frame.");

  nanobind::enum_<JointType>(m, "JointType",
                             "Enumeration that describes different types of joints.")
      .value("UNKNOWN", JointType::UNKNOWN)
      .value("PRISMATIC", JointType::PRISMATIC)
      .value("REVOLUTE", JointType::REVOLUTE)
      .value("CONTINUOUS", JointType::CONTINUOUS)
      .value("PLANAR", JointType::PLANAR)
      .value("FLOATING", JointType::FLOATING);

  nanobind::class_<JointLimits>(m, "JointLimits", "Contains joint limit information.")
      .def(nanobind::init<>())
      .def_rw("min_position", &JointLimits::min_position, "The minimum positions of the joint.")
      .def_rw("max_position", &JointLimits::max_position, "The maximum positions of the joint.")
      .def_rw("max_velocity", &JointLimits::max_velocity,
              "The maximum (symmetric) velocities of the joint.")
      .def_rw("max_acceleration", &JointLimits::max_acceleration,
              "The maximum (symmetric) accelerations of the joint.")
      .def_rw("max_jerk", &JointLimits::max_jerk, "The maximum (symmetric) jerks of the joint.");

  nanobind::class_<JointMimicInfo>(m, "JointMimicInfo", "Contains joint mimic information.")
      .def(nanobind::init<>())
      .def_rw("mimicked_joint_name", &JointMimicInfo::mimicked_joint_name,
              "The name of the joint being mimicked.")
      .def_rw("scaling", &JointMimicInfo::scaling, "The scaling factor for the mimic relationship.")
      .def_rw("offset", &JointMimicInfo::offset, "The offset for the mimic relationship.");

  nanobind::class_<JointInfo>(m, "JointInfo",
                              "Contains joint information relevant to motion planning and control.")
      .def(nanobind::init<const JointType>(), "joint_type"_a)
      .def_ro("type", &JointInfo::type, "The type of the joint.")
      .def_ro("num_position_dofs", &JointInfo::num_position_dofs,
              "The number of positional degrees of freedom.")
      .def_ro("num_velocity_dofs", &JointInfo::num_velocity_dofs,
              "The number of velocity degrees of freedom.")
      .def_ro("limits", &JointInfo::limits,
              "The joint limit information for each degree of freedom.")
      .def_ro("mimic_info", &JointInfo::mimic_info, "The joint mimic information.");

  nanobind::class_<JointGroupInfo>(m, "JointGroupInfo",
                                   "Contains information about a named group of joints.")
      .def(nanobind::init<>())
      .def_rw("joint_names", &JointGroupInfo::joint_names,
              "The joint names that make up the group.")
      .def_rw("joint_indices", &JointGroupInfo::joint_indices, "The joint indices in the group.")
      .def_rw("link_names", &JointGroupInfo::link_names,
              "The link (body) names that make up the group.")
      .def_rw("q_indices", &JointGroupInfo::q_indices, "The position vector indices in the group.")
      .def_rw("v_indices", &JointGroupInfo::v_indices, "The velocity vector indices in the group.")
      .def_rw("has_continuous_dofs", &JointGroupInfo::has_continuous_dofs,
              "Whether the group has any continuous degrees of freedom.")
      .def_rw("nq_collapsed", &JointGroupInfo::nq_collapsed,
              "The number of collapsed degrees of freedom.")
      .def("__repr__", [](const JointGroupInfo& info) {
        std::stringstream ss;
        ss << info;
        return ss.str();
      });

  nanobind::class_<NamedJointState>(
      m, "NamedJointState",
      "A specific joint state with a meaningful name, associated with a specific joint group.")
      .def(nanobind::init<>())
      .def_rw("state_name", &NamedJointState::state_name, "The name of this state.")
      .def_rw("group_name", &NamedJointState::group_name,
              "The name of the group this state is scoped by.")
      .def_rw("positions", &NamedJointState::positions,
              "The joint group positions in Pinocchio layout, ordered like the group's "
              "q_indices, with continuous joints expanded to [cos, sin].");

  nanobind::class_<JointPath>(m, "JointPath", "Contains a path of joint configurations.")
      .def(nanobind::init<>())
      .def_rw("joint_names", &JointPath::joint_names, "The list of joint names.")
      .def_rw("positions", &JointPath::positions, "The list of joint configuration positions.")
      .def("__repr__", [](const JointPath& path) {
        std::stringstream ss;
        ss << path;
        return ss.str();
      });

  nanobind::class_<JointTrajectory>(m, "JointTrajectory",
                                    "Contains a trajectory of joint configurations.")
      .def(nanobind::init<>())
      .def_rw("joint_names", &JointTrajectory::joint_names, "The list of joint names.")
      .def_rw("times", &JointTrajectory::times, "The list of times.")
      .def_rw("positions", &JointTrajectory::positions, "The list of joint positions.")
      .def_rw("velocities", &JointTrajectory::velocities, "The list of joint velocities.")
      .def_rw("accelerations", &JointTrajectory::accelerations, "The list of joint acceleration.")
      .def("__repr__", [](const JointTrajectory& traj) {
        std::stringstream ss;
        ss << traj;
        return ss.str();
      });

  nanobind::class_<CartesianPath>(m, "CartesianPath",
                                  "Contains a path of Cartesian configurations.")
      .def(nanobind::init<>())
      .def(nanobind::init<const std::vector<std::string>&, const std::vector<std::string>&,
                          const std::vector<std::vector<Eigen::Matrix4d>>&>(),
           nanobind::arg("base_frames"), nanobind::arg("tip_frames"), nanobind::arg("tforms"))
      .def_rw("base_frames", &CartesianPath::base_frames,
              "The names of the base frames. An empty frame name means the world frame.")
      .def_rw("tip_frames", &CartesianPath::tip_frames, "The names of the tip frames.")
      .def_rw("tforms", &CartesianPath::tforms,
              "The Cartesian transforms from each base frame to each tip frame.")
      .def("__repr__", [](const CartesianPath& path) {
        std::stringstream ss;
        ss << path;
        return ss.str();
      });

  nanobind::class_<CartesianTrajectory>(m, "CartesianTrajectory",
                                        "Contains a trajectory of Cartesian configurations.")
      .def(nanobind::init<>())
      .def(nanobind::init<std::vector<std::string>, std::vector<std::string>, std::vector<double>,
                          std::vector<std::vector<Eigen::Matrix4d>>>(),
           nanobind::arg("base_frames"), nanobind::arg("tip_frames"), nanobind::arg("times"),
           nanobind::arg("tforms"))
      .def_rw("base_frames", &CartesianTrajectory::base_frames,
              "The names of the base frames. An empty frame name means the world frame.")
      .def_rw("tip_frames", &CartesianTrajectory::tip_frames, "The names of the tip frames.")
      .def_rw("times", &CartesianTrajectory::times, "The list of times.")
      .def_rw("tforms", &CartesianTrajectory::tforms,
              "The Cartesian transforms from each base frame to each tip frame.")
      .def("__repr__", [](const CartesianTrajectory& traj) {
        std::stringstream ss;
        ss << traj;
        return ss.str();
      });
}

void init_core_geometry_wrappers(nanobind::module_& m) {
  nanobind::class_<Box>(m, "Box", "Temporary wrapper struct to represent a box geometry.")
      .def(nanobind::init<const double, const double, const double>(), "x"_a, "y"_a, "z"_a);
  nanobind::class_<Sphere>(m, "Sphere", "Temporary wrapper struct to represent a sphere geometry.")
      .def(nanobind::init<const double>(), "radius"_a);
  nanobind::class_<Cylinder>(m, "Cylinder",
                             "Temporary wrapper struct to represent a cylinder geometry.")
      .def(nanobind::init<const double, const double>(), "radius"_a, "length"_a);
  nanobind::class_<Mesh>(m, "Mesh",
                         "Temporary wrapper struct to represent a triangle mesh geometry.")
      .def(nanobind::init<const std::filesystem::path&, const Eigen::Vector3d&>(), "filename"_a,
           "scale"_a = Eigen::Vector3d::Ones());
  nanobind::class_<OcTree>(m, "OcTree", "Temporary wrapper struct to represent an octree geometry.")
      .def(nanobind::init<const std::vector<Eigen::Matrix<double, 6, 1>>&, const double>(),
           "boxes"_a, "resolution"_a);
}

void init_core_scene(nanobind::module_& m) {
  nanobind::class_<PinocchioSceneDescription>(m, "PinocchioSceneDescription",
                                              "Pinocchio model and collision geometry.");
  m.def("loadTextFile", &loadTextFile, "Reads a text file from disk.", "path"_a);
  nanobind::class_<YAML::Node>(m, "YamlNode", "Parsed YAML document.");
  m.def("loadJointLimitsConfig", &loadJointLimitsConfig, "Loads a joint-limits config from disk.",
        "path"_a);
  m.def("loadUrdfSceneDescriptionFromXml", &loadUrdfSceneDescriptionFromXml,
        "Builds a PinocchioSceneDescription from URDF XML. `package_paths` resolve `package://` "
        "mesh paths.",
        "urdf_xml"_a, "package_paths"_a = std::vector<std::filesystem::path>());
  m.def("loadUrdfSceneDescription", &loadUrdfSceneDescription,
        "Loads a URDF file into a PinocchioSceneDescription. `package_paths` resolve "
        "`package://` mesh paths.",
        "urdf_path"_a, "package_paths"_a = std::vector<std::filesystem::path>());
  m.def("loadMjcfModel", &loadMjcfModel, "Loads an MJCF file into a PinocchioSceneDescription.",
        "mjcf_path"_a);

  nanobind::class_<Scene>(m, "Scene", "Primary scene representation for planning and control.")
      .def(nanobind::init<const std::string&, const PinocchioSceneDescription&>(), "name"_a,
           "description"_a)
      .def(
          "clone",
          [](const Scene& self, const std::optional<std::string>& name) {
            return std::shared_ptr<Scene>(self.clone(name));
          },
          "name"_a = nanobind::none(),
          "Creates an independent copy of this scene, optionally with a new name. Collision "
          "geometry shapes (meshes, octrees) are shared with the original; the RNG state is "
          "copied.")
      .def("getName", &Scene::getName, "Gets the scene's name.")
      .def("getJointNames", &Scene::getJointNames,
           "Gets the scene's actuated joint names (non-mimic joints only).")
      .def("getJointNamesWithMimics", &Scene::getJointNamesWithMimics,
           "Gets the scene's full joint names, including mimic joints.")
      .def("getJointInfo", unwrap_expected(&Scene::getJointInfo),
           "Gets the information for a specific joint.", "joint_name"_a)
      .def("configurationDistance", &Scene::configurationDistance,
           "Gets the distance between two joint configurations.", "q_start"_a, "q_end"_a)
      .def("setRngSeed", &Scene::setRngSeed, "Sets the seed for the random number generator (RNG).",
           "seed"_a)
      .def("randomPositions", nanobind::overload_cast<>(&Scene::randomPositions),
           "Generates random positions for the robot model.")
      .def("randomCollisionFreePositions",
           nanobind::overload_cast<size_t>(&Scene::randomCollisionFreePositions),
           "Generates random collision-free positions for the robot model.", "max_samples"_a = 1000)
      .def("randomCollisionFreePositions",
           nanobind::overload_cast<const std::vector<std::string>&, const Eigen::VectorXd&, size_t>(
               &Scene::randomCollisionFreePositions),
           "Generates random collision-free positions, randomizing only the specified joints and "
           "taking all others from the reference configuration.",
           "joint_names"_a, "q_reference"_a, "max_samples"_a = 1000)
      .def("setCollisionMargins", unwrap_expected(&Scene::setCollisionMargins),
           "Sets collision clearances in meters for the scene and future contexts. "
           "Each call replaces the current settings. An override by link or object name "
           "replaces the default. If both bodies have overrides, the larger one applies.",
           "default_margin"_a, "overrides"_a = std::map<std::string, double>{})
      .def("hasCollisions", &Scene::hasCollisions,
           "Checks collisions at specified joint positions.", "q"_a, "debug"_a = false)
      .def("getCollidingPairs", &Scene::getCollidingPairs,
           "Finds every colliding body pair at specified joint positions, as (body1, body2) tuples "
           "named as setCollisionMargins() accepts them. The two names of a pair are in sorted "
           "order "
           "and the list is sorted without duplicates.",
           "q"_a)
      .def("isValidConfiguration", &Scene::isValidConfiguration,
           "Checks if the specified joint positions are valid with respect to joint limits.", "q"_a)
      .def("clampToValidConfiguration", &Scene::clampToValidConfiguration,
           "Clamps the specified joint positions to valid joint limits.", "q"_a)
      .def("toFullJointPositions",
           nanobind::overload_cast<const std::string&, const Eigen::VectorXd&>(
               &Scene::toFullJointPositions, nanobind::const_),
           "Converts partial joint positions to full joint positions.", "group_name"_a, "q"_a)
      .def("toFullJointVelocities",
           nanobind::overload_cast<const std::string&, const Eigen::VectorXd&>(
               &Scene::toFullJointVelocities, nanobind::const_),
           "Converts partial joint velocities to full joint velocities.", "group_name"_a, "v"_a)
      .def("interpolate", &Scene::interpolate, "Interpolates between two joint configurations.",
           "q_start"_a, "q_end"_a, "fraction"_a)
      .def("integrate", &Scene::integrate,
           "Integrates a velocity vector from a configuration using Lie group operations.", "q"_a,
           "v"_a)
      .def("difference", &Scene::difference,
           "Computes the velocity vector taking one configuration to another, using Lie group "
           "operations. The inverse of integrate().",
           "q_start"_a, "q_end"_a)
      .def("forwardKinematics",
           nanobind::overload_cast<const Eigen::VectorXd&, const std::string&, const std::string&>(
               &Scene::forwardKinematics, nanobind::const_),
           "Calculates forward kinematics for a specific frame.", "q"_a, "frame_name"_a,
           "base_frame"_a = "")
      .def(
          "computeFrameJacobian",
          [](const Scene& self, const Eigen::VectorXd& q, const std::string& frame_name,
             bool local) -> Eigen::MatrixXd {
            const auto maybe_frame_id = self.getFrameId(frame_name);
            if (!maybe_frame_id) {
              throw std::runtime_error("Frame '" + frame_name +
                                       "' not found: " + maybe_frame_id.error());
            }
            const auto reference_frame =
                local ? pinocchio::ReferenceFrame::LOCAL : pinocchio::ReferenceFrame::WORLD;

            Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(6, self.getModel().nv);
            self.computeFrameJacobian(q, maybe_frame_id.value(), reference_frame, jacobian);
            return jacobian;
          },
          "Computes the frame Jacobian (6 x nv): LOCAL frame if `local` is true, else WORLD.",
          "q"_a, "frame_name"_a, "local"_a = true)
      .def(
          "computeRelativeFrameJacobian",
          [](const Scene& self, const Eigen::VectorXd& q, const std::string& frame_name,
             const std::string& base_frame, bool local) -> Eigen::MatrixXd {
            const auto maybe_frame_id = self.getFrameId(frame_name);
            if (!maybe_frame_id) {
              throw std::runtime_error("Frame '" + frame_name +
                                       "' not found: " + maybe_frame_id.error());
            }
            const auto reference_frame =
                local ? pinocchio::ReferenceFrame::LOCAL : pinocchio::ReferenceFrame::WORLD;

            Eigen::MatrixXd jacobian = Eigen::MatrixXd::Zero(6, self.getModel().nv);
            self.computeRelativeFrameJacobian(q, maybe_frame_id.value(), base_frame,
                                              reference_frame, jacobian);
            return jacobian;
          },
          "Computes the Jacobian of a frame's velocity relative to a base frame.", "q"_a,
          "frame_name"_a, "base_frame"_a, "local"_a = true)
      .def("getFrameId", unwrap_expected(&Scene::getFrameId),
           "Get the Pinocchio model ID of a frame by its name.", "name"_a)
      .def("getJointGroupInfo", unwrap_expected(&Scene::getJointGroupInfo),
           "Get the joint group information of a scene by its name.", "name"_a)
      .def("importSrdf", unwrap_expected(&Scene::importSrdf),
           "Applies groups and disabled collision pairs from an SRDF document.", "srdf_xml"_a)
      .def("importJointLimitsFromConfig", &Scene::importJointLimitsFromConfig,
           "Overrides joint limits from a parsed configuration.", "yaml_config"_a)
      .def("addGroupFromChain", unwrap_expected(&Scene::addGroupFromChain),
           "Adds a joint group defined by a kinematic chain.", "name"_a, "base_link"_a,
           "tip_link"_a)
      .def("addGroupFromGroups", unwrap_expected(&Scene::addGroupFromGroups),
           "Adds a joint group by concatenating existing groups.", "name"_a, "group_names"_a)
      .def("addGroup", unwrap_expected(&Scene::addGroup),
           "Adds a joint group from an explicit list of joints.", "name"_a, "joint_names"_a,
           "extra_link_names"_a = std::vector<std::string>{})
      .def("removeGroup", unwrap_expected(&Scene::removeGroup), "Removes a joint group by name.",
           "name"_a)
      .def("addNamedJointState", unwrap_expected(&Scene::addNamedJointState),
           "Adds a named joint state to a joint group.", "group_name"_a, "state_name"_a,
           "positions"_a)
      .def("removeNamedJointState", unwrap_expected(&Scene::removeNamedJointState),
           "Removes a named joint state from a joint group.", "group_name"_a, "state_name"_a)
      .def("getNamedJointState", unwrap_expected(&Scene::getNamedJointState),
           "Returns a named joint state.", "group_name"_a, "state_name"_a)
      .def("getNamedJointStateNames", &Scene::getNamedJointStateNames,
           "Returns a map from group names to the names of their named joint states.")
      .def("getNamedJointStatePositions", unwrap_expected(&Scene::getNamedJointStatePositions),
           "Returns the full joint positions (model.nq) for a named joint state, with the joints "
           "outside its group taken from q_reference, or the current positions if not given.",
           "group_name"_a, "state_name"_a, "q_reference"_a = std::nullopt)
      .def("getCurrentJointPositions", &Scene::getCurrentJointPositions,
           "Get the current Pinocchio configuration vector (model.nq).")
      .def("getCurrentJointPositionsWithMimics", &Scene::getCurrentJointPositionsWithMimics,
           "Get current joint positions in getJointNamesWithMimics() order, including mimic "
           "values.")
      .def("setJointPositions", &Scene::setJointPositions,
           "Set the joint positions for the full robot state.", "positions"_a)
      .def("getJointPositionIndices", &Scene::getJointPositionIndices,
           "Get the joint position indices for a set of joint names.", "joint_names"_a)
      .def("getJointVelocityIndices", &Scene::getJointVelocityIndices,
           "Get the joint velocity indices for a set of joint names.", "joint_names"_a)
      .def("getPositionLimitVectors", unwrap_expected(&Scene::getPositionLimitVectors),
           "Get the joint position limit vectors for a specified group.", "group_name"_a = "",
           "collapsed"_a = false)
      .def("getVelocityLimitVectors", unwrap_expected(&Scene::getVelocityLimitVectors),
           "Get the joint velocity limit vectors for a specified group.", "group_name"_a = "")
      .def("getAccelerationLimitVectors", unwrap_expected(&Scene::getAccelerationLimitVectors),
           "Get the joint acceleration limit vectors for a specified group.", "group_name"_a = "")
      .def("getJerkLimitVectors", unwrap_expected(&Scene::getJerkLimitVectors),
           "Get the joint jerk limit vectors for a specified group.", "group_name"_a = "")
      .def("addBoxGeometry", unwrap_expected(&Scene::addBoxGeometry),
           "Adds a box geometry to the scene.", "name"_a, "parent_frame"_a, "box"_a, "tform"_a,
           "color"_a, "allowed_collision_bodies"_a = std::vector<std::string>{})
      .def("addSphereGeometry", unwrap_expected(&Scene::addSphereGeometry),
           "Adds a sphere geometry to the scene.", "name"_a, "parent_frame"_a, "sphere"_a,
           "tform"_a, "color"_a, "allowed_collision_bodies"_a = std::vector<std::string>{})
      .def("addCylinderGeometry", unwrap_expected(&Scene::addCylinderGeometry),
           "Adds a cylinder geometry to the scene.", "name"_a, "parent_frame"_a, "cylinder"_a,
           "tform"_a, "color"_a, "allowed_collision_bodies"_a = std::vector<std::string>{})
      .def("addMeshGeometry", unwrap_expected(&Scene::addMeshGeometry),
           "Adds a triangle mesh geometry to the scene.", "name"_a, "parent_frame"_a, "mesh"_a,
           "tform"_a, "color"_a, "allowed_collision_bodies"_a = std::vector<std::string>{})
      .def("addOcTreeGeometry", unwrap_expected(&Scene::addOcTreeGeometry),
           "Adds an octree geometry to the scene.", "name"_a, "parent_frame"_a, "octree"_a,
           "tform"_a, "color"_a, "allowed_collision_bodies"_a = std::vector<std::string>{})
      .def("updateGeometryPlacement", unwrap_expected(&Scene::updateGeometryPlacement),
           "Updates the placement of an object geometry in the scene. Fails if the object is "
           "attached.",
           "name"_a, "parent_frame"_a, "tform"_a)
      .def("removeGeometry", unwrap_expected(&Scene::removeGeometry),
           "Removes a geometry from the scene. Fails if the object is attached.", "name"_a)
      .def("attachObject", unwrap_expected(&Scene::attachObject),
           "Attaches an object in the scene to a parent frame. Disables collisions between the "
           "object and all geometry objects attached to the parent frame, as well as the "
           "object and all geometries or frames specified in allowed_collision_bodies. If tform "
           "is not given, the object keeps its current world pose. Invalidates existing "
           "SceneContexts.",
           "object_name"_a, "parent_frame"_a,
           "allowed_collision_bodies"_a = std::vector<std::string>{},
           "tform"_a = std::optional<Eigen::Matrix4d>())
      .def("detachObject", unwrap_expected(&Scene::detachObject),
           "Detaches an object from its parent frame, reparenting it to the universe frame at its "
           "current world pose. Invalidates existing SceneContexts.",
           "object_name"_a)
      .def("reparentAttachedObject", unwrap_expected(&Scene::reparentAttachedObject),
           "Moves an attached object to a new parent frame, such as when handing it over. If "
           "tform is not given, the object keeps its current world pose. Invalidates existing "
           "SceneContexts.",
           "object_name"_a, "parent_frame"_a,
           "allowed_collision_bodies"_a = std::vector<std::string>{},
           "tform"_a = std::optional<Eigen::Matrix4d>())
      .def("isObjectAttached", &Scene::isObjectAttached,
           "Checks whether an object is attached via attachObject.", "object_name"_a)
      .def("getCollisionGeometryIDs", unwrap_expected(&Scene::getCollisionGeometryIds),
           "Gets a list of collision geometry IDs corresponding to a specified body.", "body"_a)
      .def("getRobotCollisionGeometryIds", &Scene::getRobotCollisionGeometryIds,
           "Gets the collision geometry IDs belonging to the robot model itself (excluding "
           "objects added to the scene).")
      .def("setCollisions",
           unwrap_expected(
               nanobind::overload_cast<const std::string&, const std::string&, const bool>(
                   &Scene::setCollisions)),
           "Sets the allowable collisions for a pair of bodies in the model.", "body1"_a, "body2"_a,
           "enable"_a)
      .def("setCollisions",
           unwrap_expected(
               nanobind::overload_cast<const std::vector<std::pair<std::string, std::string>>&,
                                       const bool>(&Scene::setCollisions)),
           "Sets the allowable collisions for many body pairs, rebuilding collision data once.",
           "pairs"_a, "enable"_a)
      .def("allowAdjacentLinkCollisions", unwrap_expected(&Scene::allowAdjacentLinkCollisions),
           "Allows collisions between every parent-child link pair in the kinematic tree.")
      .def("__repr__", [](const Scene& scene) {
        std::stringstream ss;
        ss << scene;
        return ss.str();
      });

  nanobind::class_<SceneContext>(
      m, "SceneContext",
      "Per-thread scratch for scene queries: Pinocchio data, geometry data, world AABBs, "
      "a random number generator, and a current configuration.\n\n"
      "Each method is the Scene query of the same name, run against this context's private "
      "scratch; give each thread its own. Adding or removing geometry, or changing collision "
      "pairs, leaves that scratch stale and the collision queries report the mismatch, so build "
      "a new context after such a change.")
      // The context borrows the scene (and its model and geometry model) by reference.
      .def(nanobind::init<const Scene&>(), nanobind::keep_alive<1, 2>(), "scene"_a,
           "Builds a context over `scene`'s current collision geometry.")
      .def("setCollisionMargins", unwrap_expected(&SceneContext::setCollisionMargins),
           "Sets collision clearances in meters for this context only. "
           "Each call replaces the current settings. An override by link or object name "
           "replaces the default. If both bodies have overrides, the larger one applies.",
           "default_margin"_a, "overrides"_a = std::map<std::string, double>{})
      .def("hasCollisions", &SceneContext::hasCollisions,
           "Checks collisions at the given joint positions.", "q"_a, "debug"_a = false)
      .def("getCollidingPairs", &SceneContext::getCollidingPairs,
           "Finds all colliding body pairs using this context's margins.", "q"_a)
      .def("computeDistances", &SceneContext::computeDistances,
           "Computes the distance for every active collision pair into this context's data.", "q"_a,
           "broadphase_margin"_a = std::optional<double>())
      .def("forwardKinematics", &SceneContext::forwardKinematics,
           "Calculates forward kinematics for a specific frame.", "q"_a, "frame_name"_a,
           "base_frame"_a = "")
      .def("updateFramePlacements", &SceneContext::updateFramePlacements,
           "Runs forward kinematics and refreshes every frame placement.", "q"_a)
      .def("computeJointJacobians", &SceneContext::computeJointJacobians,
           "Computes the joint Jacobians for every joint.", "q"_a)
      .def(
          "computeDistanceJacobian",
          [](const SceneContext& self, std::size_t pair_index) -> Eigen::VectorXd {
            Eigen::RowVectorXd jacobian(self.getModel().nv);
            self.computeDistanceJacobian(pair_index, jacobian);
            return jacobian.transpose();
          },
          "Computes the Jacobian of a collision pair's signed distance w.r.t. the joint "
          "velocities.",
          "pair_index"_a)
      .def("setRngSeed", &SceneContext::setRngSeed,
           "Sets the seed of this context's random number generator.", "seed"_a)
      .def("randomPositions", &SceneContext::randomPositions,
           "Generates random positions using this context's RNG.")
      .def("randomCollisionFreePositions",
           nanobind::overload_cast<size_t>(&SceneContext::randomCollisionFreePositions),
           nanobind::call_guard<nanobind::gil_scoped_release>(),
           "Generates random collision-free positions using this context's RNG and scratch.",
           "max_samples"_a = 1000)
      .def("randomCollisionFreePositions",
           nanobind::overload_cast<const std::vector<std::string>&, const Eigen::VectorXd&, size_t>(
               &SceneContext::randomCollisionFreePositions),
           nanobind::call_guard<nanobind::gil_scoped_release>(),
           "Generates random collision-free positions using this context's RNG and scratch, "
           "randomizing only the specified joints and taking all others from the reference "
           "configuration.",
           "joint_names"_a, "q_reference"_a, "max_samples"_a = 1000)
      .def("getJointPositions", &SceneContext::getJointPositions,
           "This context's current joint positions.")
      .def("setJointPositions", &SceneContext::setJointPositions,
           "Sets this context's current joint positions.", "q"_a)
      .def("toFullJointPositions", &SceneContext::toFullJointPositions,
           "Converts partial joint positions to full ones, filling non-group joints from this "
           "context's current configuration.",
           "group_name"_a, "q"_a)
      .def("isGeometryCurrent", &SceneContext::isGeometryCurrent,
           "Whether the scene's collision geometry is still the one this context was built from.")
      .def("getScene", &SceneContext::getScene, nanobind::rv_policy::reference_internal,
           "The Scene this context was built from.");
}

void init_core_constraints(nanobind::module_& m) {
  nanobind::class_<Constraint>(
      m, "Constraint", "Base class for kinematic constraints that planners enforce by projection.")
      .def("dimension", &Constraint::dimension,
           "The number of residual coordinates this constraint contributes.")
      .def("getGroupName", &Constraint::getGroupName,
           "The joint group whose degrees of freedom a projection is allowed to move.")
      .def("computeError", &Constraint::computeError,
           "Computes the constraint residual at a configuration, which is zero where the "
           "constraint is satisfied and otherwise the signed overshoot past the nearest bound.",
           "q"_a)
      .def("satisfies", &Constraint::satisfies,
           "Checks whether a configuration satisfies this constraint.", "q"_a);

  nanobind::class_<PoseConstraint, Constraint>(
      m, "PoseConstraint",
      "Constrains the pose of a robot frame to a box of allowed task space displacements.")
      .def(nanobind::init<const std::shared_ptr<Scene>, const std::string&, const std::string&,
                          const TaskSpaceVector&, const TaskSpaceVector&, const Eigen::Matrix4d&,
                          const std::string&, double, double>(),
           "scene"_a, "group_name"_a, "frame_name"_a,
           "lower_bounds"_a = TaskSpaceVector::Constant(-std::numeric_limits<double>::infinity()),
           "upper_bounds"_a = TaskSpaceVector::Constant(std::numeric_limits<double>::infinity()),
           "tform"_a = Eigen::Matrix4d::Identity(), "reference_frame"_a = "",
           "position_tolerance"_a = 1.0e-3, "orientation_tolerance"_a = 5.0e-3)
      .def("computeDisplacement", &PoseConstraint::computeDisplacement,
           "Computes the constrained frame's [x, y, z, roll, pitch, yaw] displacement from the "
           "region frame.",
           "q"_a)
      .def_prop_ro("frame_name", &PoseConstraint::getFrameName,
                   "The name of the constrained frame.")
      .def_prop_ro("reference_frame", &PoseConstraint::getReferenceFrame,
                   "The name of the frame the region transform is expressed in.")
      .def_prop_rw("tform", &PoseConstraint::getTransform, &PoseConstraint::setTransform,
                   "The pose of the region frame relative to the reference frame.")
      .def_prop_ro("lower_bounds", &PoseConstraint::getLowerBounds,
                   "The lower bounds on the frame's task space displacement.")
      .def_prop_ro("upper_bounds", &PoseConstraint::getUpperBounds,
                   "The upper bounds on the frame's task space displacement.")
      .def_prop_ro("position_tolerance", &PoseConstraint::getPositionTolerance,
                   "The position residual norm, in meters, below which the constraint is "
                   "satisfied.")
      .def_prop_ro("orientation_tolerance", &PoseConstraint::getOrientationTolerance,
                   "The orientation residual norm, in radians, below which the constraint is "
                   "satisfied.");

  nanobind::class_<CenterOfMassConstraint, Constraint>(
      m, "CenterOfMassConstraint",
      "Constrains the robot's center of mass to a world-frame box or support polygon.")
      .def(nanobind::init<const std::shared_ptr<Scene>, const std::string&, const Eigen::Vector3d&,
                          const Eigen::Vector3d&, double>(),
           "scene"_a, "group_name"_a, "lower_bounds"_a, "upper_bounds"_a, "tolerance"_a = 1.0e-3)
      .def(nanobind::init<const std::shared_ptr<Scene>, const std::string&, const Eigen::MatrixX2d&,
                          double, double>(),
           "scene"_a, "group_name"_a, "contact_points"_a, "margin"_a = 0.0, "tolerance"_a = 1.0e-3,
           "Keeps the center of mass inside the convex hull of world-frame xy contact points, "
           "shrunk by a margin.")
      .def("computeCenterOfMass", &CenterOfMassConstraint::computeCenterOfMass,
           "Computes the world-frame center of mass at a configuration.", "q"_a);

  nanobind::class_<ConstraintProjectorOptions>(m, "ConstraintProjectorOptions",
                                               "Options struct for constraint projection.")
      .def(nanobind::init<double, size_t, double, double, double>(), "path_step_size"_a = 0.1,
           "max_iters"_a = 50, "correction_step_size"_a = 1.0, "damping"_a = 1.0e-6,
           "convergence_ratio"_a = 0.1)
      .def_rw("path_step_size", &ConstraintProjectorOptions::path_step_size,
              "The configuration-space step size taken between projections.")
      .def_rw("max_iters", &ConstraintProjectorOptions::max_iters,
              "The maximum number of projection iterations before giving up.")
      .def_rw("correction_step_size", &ConstraintProjectorOptions::correction_step_size,
              "The fraction of each computed correction to apply per projection iteration.")
      .def_rw("damping", &ConstraintProjectorOptions::damping,
              "Damping value for the Jacobian pseudoinverse.")
      .def_rw("convergence_ratio", &ConstraintProjectorOptions::convergence_ratio,
              "The fraction of each constraint's tolerance the projection converges to, leaving "
              "headroom for the interpolation between projected configurations. Must be in "
              "(0, 1].");

  nanobind::class_<ConstraintProjector>(
      m, "ConstraintProjector",
      "Projects joint configurations onto the intersection of a set of constraints.")
      .def(nanobind::init<const std::shared_ptr<Scene>, const std::string&,
                          const std::vector<std::shared_ptr<Constraint>>&,
                          const ConstraintProjectorOptions&>(),
           "scene"_a, "group_name"_a, "constraints"_a, "options"_a = ConstraintProjectorOptions())
      .def("satisfies", &ConstraintProjector::satisfies,
           "Checks whether a configuration satisfies every constraint.", "q"_a)
      .def(
          "project",
          [](ConstraintProjector& self,
             const Eigen::VectorXd& q) -> std::optional<Eigen::VectorXd> {
            Eigen::VectorXd q_projected = q;
            if (!self.project(q_projected)) {
              return std::nullopt;
            }
            return q_projected;
          },
          "Projects a configuration onto the constraints, returning None if the projection did "
          "not converge.",
          "q"_a)
      .def("satisfiesAlongPath", &ConstraintProjector::satisfiesAlongPath,
           "Checks whether a straight-line configuration-space path stays inside the constraints.",
           "q_start"_a, "q_end"_a, "max_step_size"_a, "check_endpoints"_a = true)
      .def("empty", &ConstraintProjector::empty,
           "Whether the projector holds no constraints, and is therefore a no-op.");
}

void init_core_path_utils(nanobind::module_& m) {
  m.def("computeFramePath",
        nanobind::overload_cast<const Scene&, const Eigen::VectorXd&, const Eigen::VectorXd&,
                                const std::string&, const double>(&computeFramePath),
        "Computes the Cartesian path of a specified frame by interpolating sparse positions.",
        "scene"_a, "q_start"_a, "q_end"_a, "frame_name"_a, "max_step_size"_a);
  m.def("computeFramePath",
        nanobind::overload_cast<const Scene&, const std::vector<Eigen::VectorXd>&,
                                const std::string&>(&computeFramePath),
        "Computes the Cartesian path of a specified frame using a vector of provided points.",
        "scene"_a, "q_vec"_a, "frame_name"_a);
  m.def("hasCollisionsAlongPath",
        nanobind::overload_cast<const Scene&, const Eigen::VectorXd&, const Eigen::VectorXd&,
                                const double, const bool, const bool>(&hasCollisionsAlongPath),
        "Checks collisions along a specified configuration space path. Uses the Scene's own "
        "collision scratch, so it is not safe to call concurrently on one Scene.",
        "scene"_a, "q_start"_a, "q_end"_a, "max_step_size"_a, "bisection"_a = false,
        "check_endpoints"_a = true);
  m.def("computePathLength", unwrap_expected(&computePathLength),
        "Computes the total configuration-space length of a joint path.", "scene"_a, "group_name"_a,
        "path"_a);

  nanobind::class_<PathShortcuttingOptions>(m, "PathShortcuttingOptions",
                                            "Options struct for path shortcutting.")
      .def(nanobind::init<const std::string&, double, unsigned int, int, unsigned int, unsigned int,
                          const ConstraintProjectorOptions&, double>(),
           "group_name"_a = "", "max_step_size"_a = 0.05, "max_iters"_a = 100, "seed"_a = 0,
           "max_convergence_iters"_a = 20, "redundant_removal_iters"_a = 20,
           "constraint_projection"_a = ConstraintProjectorOptions(),
           "constrained_min_detour_ratio"_a = 1.1)
      .def_rw("group_name", &PathShortcuttingOptions::group_name,
              "The joint group name to be used for path shortcutting.")
      .def_rw("max_step_size", &PathShortcuttingOptions::max_step_size,
              "Maximum step size used in collision checking, and the minimum separable distance "
              "between points in a shortcut.")
      .def_rw("max_iters", &PathShortcuttingOptions::max_iters,
              "Maximum number of iterations of random sampling.")
      .def_rw("seed", &PathShortcuttingOptions::seed,
              "Seed for the random generator. If < 0, a random seed is used.")
      .def_rw("max_convergence_iters", &PathShortcuttingOptions::max_convergence_iters,
              "Stop early once this many consecutive iterations fail to apply a shortcut. A value "
              "of 0 disables early stopping.")
      .def_rw(
          "redundant_removal_iters", &PathShortcuttingOptions::redundant_removal_iters,
          "Cadence (in iterations) at which to interleave the redundant-vertex removal pass that "
          "cleans up the micro-segments introduced by shortcutting. Must be greater than 0.")
      .def_rw("constraint_projection", &PathShortcuttingOptions::constraint_projection,
              "Options for the projection used when shortcutting with constraints.")
      .def_rw("constrained_min_detour_ratio",
              &PathShortcuttingOptions::constrained_min_detour_ratio,
              "With constraints, the ratio of a section's length to the straight distance between "
              "its ends below which no projected shortcut is attempted.");

  nanobind::class_<PathShortcutter>(
      m, "PathShortcutter", "Shortcuts joint paths with random sampling and checking connections.")
      .def(nanobind::init<const std::shared_ptr<Scene>, const PathShortcuttingOptions&>(),
           "scene"_a, "options"_a)
      .def("shortcut", unwrap_expected(&PathShortcutter::shortcut),
           nanobind::call_guard<nanobind::gil_scoped_release>(),
           "Attempts to shortcut a specified path, optionally keeping it on a set of constraints. "
           "The joints outside the group stay at q_reference, or at the scene's current positions "
           "if it is None.",
           "path"_a, "constraints"_a = std::vector<std::shared_ptr<Constraint>>{},
           "q_reference"_a = nanobind::none())
      .def("getPathLengths", unwrap_expected(&PathShortcutter::getPathLengths),
           "Computes configuration distances from the start to each pose in a path.", "path"_a)
      .def("getConfigurationAtPathLength", &PathShortcutter::getConfigurationAtPathLength,
           "Gets the full joint configuration at a given length along a path. The joints outside "
           "the group are at the scene's current positions.",
           "path"_a, "path_lengths"_a, "length"_a);
}

void init_core_pose_utils(nanobind::module_& m) {
  m.def("poseError", &poseError,
        "Computes the (position error [m], orientation error [rad]) between two SE(3) transforms "
        "expressed in the same frame.",
        "a"_a, "b"_a);
  m.def("interpolatePose", &interpolatePose,
        "Interpolates between two SE(3) transforms: linear in position, SLERP in orientation.",
        "start"_a, "end"_a, "fraction"_a);
}

void init_core_scene_utils(nanobind::module_& m) {
  m.def("collapseContinuousJointPositions", unwrap_expected(&collapseContinuousJointPositions),
        "Collapses a joint position vector's continuous joints for downstream algorithms.",
        "scene"_a, "group_name"_a, "q_orig"_a);
  m.def("expandContinuousJointPositions", unwrap_expected(&expandContinuousJointPositions),
        "Expands a joint position vector's continuous joints from downstream algorithms.",
        "scene"_a, "group_name"_a, "q_orig"_a);
}

void init_core_robot_body_filter(nanobind::module_& m) {
  nanobind::enum_<RobotBodyFilterMethod>(
      m, "RobotBodyFilterMethod",
      "The test used by RobotBodyFilter to classify points near the robot geometry.")
      .value("Narrowphase", RobotBodyFilterMethod::Narrowphase,
             "Exact for every geometry type, including meshes: each candidate point gets a Coal "
             "narrowphase query against the padded geometry (one GJK/BVH query per point).")
      .value("PaddedObb", RobotBodyFilterMethod::PaddedObb,
             "Conservative: each candidate point is checked against the geometry's padded "
             "oriented bounding box (OBB). Much faster, but over-removes points near box corners, "
             "so it always removes a superset of Narrowphase's points.");

  nanobind::class_<RobotBodyFilterOptions>(m, "RobotBodyFilterOptions",
                                           "Options struct for the robot body filter.")
      .def(nanobind::init<double, RobotBodyFilterMethod, size_t>(), "padding"_a,
           "method"_a = RobotBodyFilterMethod::Narrowphase, "num_threads"_a = 0)
      .def_rw("padding", &RobotBodyFilterOptions::padding,
              "Distance, in meters, around the robot's collision geometry within which points "
              "are considered part of the robot body. Must be non-negative.")
      .def_rw("method", &RobotBodyFilterOptions::method, "The classification test to use.")
      .def_rw("num_threads", &RobotBodyFilterOptions::num_threads,
              "Number of threads used to classify points, or 0 to use all hardware threads. "
              "At most one thread is spawned per block of points, so small clouds run serially.");

  nanobind::class_<RobotBodyFilter>(
      m, "RobotBodyFilter",
      "Filters points that lie on or near the robot's own collision geometry.\n\n"
      "Removes the robot's body from a sensor point cloud (or octree cells) so it does not see "
      "itself as an obstacle. Both methods share a broadphase cull against the padded "
      "world-frame AABB of every robot collision geometry and differ only in the test run on the "
      "surviving candidates; see RobotBodyFilterMethod.\n\n"
      "Thread safety and lifetime: the filter owns private Pinocchio scratch, so distinct "
      "filters may run concurrently on one Scene, but one filter must not be shared across "
      "threads. Only the robot's own collision geometry is filtered against, and it is copied "
      "at construction, so adding or removing scene objects does not require a rebuild.")
      .def(nanobind::init<const std::shared_ptr<Scene>&, const RobotBodyFilterOptions&>(),
           "scene"_a, "options"_a,
           "Constructs a filter over the scene's current robot collision geometry.")
      .def("computeMask", &RobotBodyFilter::computeMask,
           nanobind::call_guard<nanobind::gil_scoped_release>(),
           "Classifies each point against the padded robot geometry at a joint configuration.",
           "q"_a, "points"_a, "extra_padding"_a = std::nullopt)
      .def("filterPoints", &RobotBodyFilter::filterPoints,
           nanobind::call_guard<nanobind::gil_scoped_release>(),
           "Returns only the points outside the padded robot body at a joint configuration.", "q"_a,
           "points"_a, "extra_padding"_a = std::nullopt)
      .def("getOptions", &RobotBodyFilter::getOptions, "The filter options.");
}

}  // namespace roboplan
