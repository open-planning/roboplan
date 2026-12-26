#include <algorithm>
#include <cmath>
#include <fstream>
#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <limits>
#include <map>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <roboplan/core/constraints.hpp>
#include <roboplan/core/path_utils.hpp>
#include <roboplan/core/scene.hpp>
#include <roboplan/core/scene_utils.hpp>
#include <roboplan_example_models/resources.hpp>

namespace {
constexpr double kTolerance = 1e-4;
}

namespace roboplan {

using ::testing::ContainerEq;
using ::testing::Not;

OcTree createPointcloud() {
  // Create octree with resolution 0.1 which generates Box(1.0, 1.0, 0.5)
  const double resolution = 0.1;
  Eigen::Matrix<double, 500, 3> point_cloud;
  for (size_t x = 0; x < 10; ++x) {
    for (size_t y = 0; y < 10; ++y) {
      for (size_t z = 0; z < 5; ++z) {
        point_cloud(50 * x + 5 * y + z, 0) = x;
        point_cloud(50 * x + 5 * y + z, 1) = y;
        point_cloud(50 * x + 5 * y + z, 2) = z;
      }
    }
  }

  return OcTree(coal::makeOctree(point_cloud, resolution));
}

class RoboPlanSceneTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto model_prefix = example_models::get_package_models_dir();
    urdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.urdf";
    srdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.srdf";
    package_paths = {example_models::get_package_share_dir()};
    yaml_config_path = model_prefix / "ur_robot_model" / "ur5_config.yaml";
    const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
    scene = std::make_unique<Scene>("test_scene", description);
    scene->importJointLimitsFromConfig(loadJointLimitsConfig(yaml_config_path));
    if (const auto imported = scene->importSrdf(loadTextFile(srdf_path)); !imported) {
      throw std::runtime_error(imported.error());
    }
  }

public:
  // No default constructor, so must be a pointer.
  std::unique_ptr<Scene> scene;
  std::filesystem::path urdf_path;
  std::filesystem::path srdf_path;
  std::vector<std::filesystem::path> package_paths;
  std::filesystem::path yaml_config_path;
};

TEST_F(RoboPlanSceneTest, SceneProperties) {
  EXPECT_EQ(scene->getName(), "test_scene");
  EXPECT_EQ(scene->getModel().nq, 6u);
  EXPECT_THAT(scene->getJointNames(),
              ContainerEq(std::vector<std::string>{"shoulder_pan_joint", "shoulder_lift_joint",
                                                   "elbow_joint", "wrist_1_joint", "wrist_2_joint",
                                                   "wrist_3_joint"}));

  const auto maybe_joint_info = scene->getJointInfo("shoulder_pan_joint");
  ASSERT_TRUE(maybe_joint_info.has_value()) << maybe_joint_info.error();
  const auto& joint_info = maybe_joint_info.value();
  EXPECT_EQ(joint_info.type, JointType::REVOLUTE);
  EXPECT_EQ(joint_info.num_position_dofs, 1u);
  EXPECT_EQ(joint_info.num_velocity_dofs, 1u);
  ASSERT_EQ(joint_info.limits.min_position.size(), 1u);
  EXPECT_NEAR(joint_info.limits.min_position[0], -std::numbers::pi, kTolerance);
  ASSERT_EQ(joint_info.limits.max_position.size(), 1u);
  EXPECT_NEAR(joint_info.limits.max_position[0], std::numbers::pi, kTolerance);
  ASSERT_EQ(joint_info.limits.max_velocity.size(), 1u);
  EXPECT_NEAR(joint_info.limits.max_velocity[0], 3.15, kTolerance);
  ASSERT_EQ(joint_info.limits.max_acceleration.size(), 1u);
  EXPECT_NEAR(joint_info.limits.max_acceleration[0], 5.0, kTolerance);
  ASSERT_EQ(joint_info.limits.max_jerk.size(), 1u);
  EXPECT_NEAR(joint_info.limits.max_jerk[0], 10.0, kTolerance);

  std::cout << *scene;  // Test printing for good measure
}

TEST_F(RoboPlanSceneTest, RandomPositions) {
  // Test subsequent pseudorandom values.
  const auto orig_random_positions = scene->randomPositions();
  const auto new_random_positions = scene->randomPositions();
  EXPECT_EQ(orig_random_positions.size(), 6);
  EXPECT_THAT(orig_random_positions, Not(ContainerEq(new_random_positions)));

  // Test seeded values.
  scene->setRngSeed(1234);
  const auto orig_seeded_positions = scene->randomPositions();
  EXPECT_EQ(orig_seeded_positions.size(), 6);
  scene->setRngSeed(1234);  // reset seed
  const auto new_seeded_positions = scene->randomPositions();
  EXPECT_THAT(orig_seeded_positions, ContainerEq(new_seeded_positions));
}

TEST_F(RoboPlanSceneTest, CollisionCheck) {
  // Collision free
  Eigen::VectorXd q_free(6);
  q_free << 0.0, -1.57, 0.0, 0.0, 0.0, 0.0;
  EXPECT_FALSE(scene->hasCollisions(q_free));

  // In collision
  Eigen::VectorXd q_coll(6);
  q_coll << 0.0, -1.57, 3.0, 0.0, 0.0, 0.0;
  EXPECT_TRUE(scene->hasCollisions(q_coll));
}

TEST_F(RoboPlanSceneTest, CollisionCheckAlongPath) {
  // Collision free
  Eigen::VectorXd q_start_free(6);
  q_start_free << 0.0, -1.57, 0.0, 0.0, 0.0, 0.0;
  Eigen::VectorXd q_end_free(6);
  q_end_free << 1.0, -1.57, 1.57, 0.0, 0.0, 0.0;
  EXPECT_FALSE(hasCollisionsAlongPath(*scene, q_start_free, q_end_free, 0.05));

  Eigen::VectorXd q_end_coll(6);
  q_end_coll << 0.0, -1.57, 3.0, 0.0, 0.0, 0.0;
  EXPECT_TRUE(hasCollisionsAlongPath(*scene, q_start_free, q_end_coll, 0.05));
}

TEST_F(RoboPlanSceneTest, GetFrameMapReturnsCorrectMapping) {
  const auto model = scene->getModel();

  // Verify the frame IDs are correct
  for (const auto& frame : model.frames) {
    if (frame.name == "universe")
      continue;
    EXPECT_EQ(scene->getFrameId(frame.name), model.getFrameId(frame.name));
  }
}

TEST_F(RoboPlanSceneTest, TestForwardKinematics) {
  // Collision free
  Eigen::VectorXd q(6);
  q << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  const auto fk = scene->forwardKinematics(q, "tool0");

  // Expected transformation matrix for zero configuration for a UR5e
  Eigen::Matrix4d expected;
  expected << -1.0, 0.0, 0.0, 0.81725, 0.0, 0.0, 1.0, 0.19145, 0.0, 1.0, 0.0, -0.005491, 0.0, 0.0,
      0.0, 1.0;
  EXPECT_TRUE(fk.isApprox(expected, 1e-6));

  // Compute FK from the wrist to the tool
  const auto fk_wrist = scene->forwardKinematics(q, "tool0", "wrist_1_link");

  // Expected transformation matrix for zero configuration from the wrist to the tooltip
  expected << 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.1753, 0.0, -1.0, 0.0, 0.09465, 0.0, 0.0, 0.0,
      1.0;
  EXPECT_TRUE(fk_wrist.isApprox(expected, 1e-6));
}

TEST_F(RoboPlanSceneTest, TestFrameJacobianSameBaseAndTipIsZero) {
  // When frame_id == base_frame_id the relative Jacobian must be zero: the EE is
  // stationary relative to itself regardless of which joints move.
  Eigen::VectorXd q(6);
  q << 0.5, -0.5, 1.0, 0.0, 0.3, 0.0;

  const auto maybe_frame_id = scene->getFrameId("tool0");
  ASSERT_TRUE(maybe_frame_id.has_value());
  const pinocchio::FrameIndex frame_id = maybe_frame_id.value();

  for (auto rf : {pinocchio::LOCAL, pinocchio::LOCAL_WORLD_ALIGNED, pinocchio::WORLD}) {
    Eigen::MatrixXd J = Eigen::MatrixXd::Zero(6, scene->getModel().nv);
    scene->computeRelativeFrameJacobian(q, frame_id, "tool0", rf, J);
    EXPECT_NEAR(J.norm(), 0.0, kTolerance)
        << "Relative Jacobian should be zero when base frame == tip frame";
  }
}

TEST_F(RoboPlanSceneTest, TestFrameJacobianBaseFrameNumerical) {
  // Property-based verification of the relative Jacobian for tool0 relative to
  // wrist_1_link on the UR5. Two mathematically certain properties hold regardless
  // of reference frame convention:
  //
  // 1. Joints UPSTREAM of the base frame (joints 0-3: shoulder_pan, shoulder_lift,
  //    elbow, wrist_1) move the entire sub-arm rigidly → no relative motion between
  //    wrist_1_link and tool0 → J_rel[:,0:4] = 0.
  //
  // 2. Joints DOWNSTREAM of the base frame (joints 4-5: wrist_2, wrist_3) do not
  //    affect wrist_1_link at all → J_rel[:,4:6] = J_ee_abs[:,4:6].
  Eigen::VectorXd q(6);
  q << 0.5, -0.5, 1.0, 0.2, 0.3, -0.1;
  const int nv = scene->getModel().nv;

  const auto maybe_ee_id = scene->getFrameId("tool0");
  const auto maybe_base_id = scene->getFrameId("wrist_1_link");
  ASSERT_TRUE(maybe_ee_id.has_value());
  ASSERT_TRUE(maybe_base_id.has_value());
  const pinocchio::FrameIndex ee_id = maybe_ee_id.value();

  // Relative Jacobian (tool0 relative to wrist_1_link)
  Eigen::MatrixXd J_rel = Eigen::MatrixXd::Zero(6, nv);
  scene->computeRelativeFrameJacobian(q, ee_id, "wrist_1_link", pinocchio::LOCAL_WORLD_ALIGNED,
                                      J_rel);

  // Absolute EE Jacobian (no base frame)
  Eigen::MatrixXd J_ee = Eigen::MatrixXd::Zero(6, nv);
  scene->computeFrameJacobian(q, ee_id, pinocchio::LOCAL_WORLD_ALIGNED, J_ee);

  // Property 1: upstream joints (0-3) → zero relative Jacobian columns.
  EXPECT_NEAR(J_rel.leftCols(4).norm(), 0.0, kTolerance)
      << "Joints upstream of the base frame should produce zero relative Jacobian.\n"
      << "J_rel.leftCols(4):\n"
      << J_rel.leftCols(4);

  // Property 2: downstream joints (4-5) → relative Jacobian == absolute EE Jacobian.
  EXPECT_TRUE(J_rel.rightCols(2).isApprox(J_ee.rightCols(2), kTolerance))
      << "Joints between base and EE should give J_rel == J_ee_abs.\n"
      << "J_rel.rightCols(2):\n"
      << J_rel.rightCols(2) << "\nJ_ee.rightCols(2):\n"
      << J_ee.rightCols(2);
}

TEST_F(RoboPlanSceneTest, TestCollisionGeometry) {
  // Nominally, this configuration is collision free.
  Eigen::VectorXd q(6);
  q << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  ASSERT_FALSE(scene->hasCollisions(q));

  // Add some collision objects
  const auto color = Eigen::Vector4d(0.5, 0.5, 0.5, 0.5);

  Eigen::Matrix4d box_tform = Eigen::Matrix4d::Identity();
  box_tform(2, 3) = 1.0;  // z position
  const auto add_box_result =
      scene->addBoxGeometry("test_box", "universe", Box(1.0, 1.0, 0.5), box_tform, color);
  ASSERT_TRUE(add_box_result.has_value()) << add_box_result.error();

  Eigen::Matrix4d sphere_tform = Eigen::Matrix4d::Identity();
  sphere_tform(0, 3) = 3.0;  // x position
  const auto add_sphere_result =
      scene->addSphereGeometry("test_sphere", "universe", Sphere(0.5), sphere_tform, color);
  ASSERT_TRUE(add_sphere_result.has_value()) << add_sphere_result.error();

  Eigen::Matrix4d cylinder_tform = Eigen::Matrix4d::Identity();
  cylinder_tform(0, 3) = -3.0;  // x position
  const auto add_cylinder_result = scene->addCylinderGeometry(
      "test_cylinder", "universe", Cylinder(0.25, 1.0), cylinder_tform, color);
  ASSERT_TRUE(add_cylinder_result.has_value()) << add_cylinder_result.error();

  ASSERT_FALSE(scene->hasCollisions(q));  // should still be collision free

  // Now move one of the collision objects to be in collision.
  sphere_tform(0, 3) = 0.0;
  const auto move_sphere_result =
      scene->updateGeometryPlacement("test_sphere", "universe", sphere_tform);
  ASSERT_TRUE(move_sphere_result.has_value()) << move_sphere_result.error();
  ASSERT_TRUE(scene->hasCollisions(q));

  // Remove the collision object and verify that the robot is no longer in collision.
  const auto remove_sphere_result = scene->removeGeometry("test_sphere");
  ASSERT_TRUE(remove_sphere_result.has_value()) << remove_sphere_result.error();
  ASSERT_FALSE(scene->hasCollisions(q));

  // Move the cylinder so it is in collision with the robot.
  cylinder_tform(0, 3) = 0.0;
  const auto move_cylinder_result =
      scene->updateGeometryPlacement("test_cylinder", "universe", cylinder_tform);
  ASSERT_TRUE(move_cylinder_result.has_value()) << move_cylinder_result.error();
  ASSERT_TRUE(scene->hasCollisions(q));

  // Remove the cylinder and verify that the robot is no longer in collision.
  const auto remove_cylinder_result = scene->removeGeometry("test_cylinder");
  ASSERT_TRUE(remove_cylinder_result.has_value()) << remove_cylinder_result.error();
  ASSERT_FALSE(scene->hasCollisions(q));
}

TEST_F(RoboPlanSceneTest, TestCollisionGeometryRemoveReaddReparent) {
  const auto color = Eigen::Vector4d(0.5, 0.5, 0.5, 0.5);
  const std::vector<std::string> box_names = {"test_box_1", "test_box_2", "test_box_3"};

  // Verifies that the scene's internal collision_geometry_map_ and the underlying pinocchio
  // collision model agree on the geometry's index, parent frame, and parent joint.
  auto verify_geometry = [&](const std::string& name, const std::string& expected_parent_frame) {
    // Index reported by the scene's internal collision_geometry_map_.
    const auto maybe_scene_ids = scene->getCollisionGeometryIds(name);
    ASSERT_TRUE(maybe_scene_ids.has_value()) << maybe_scene_ids.error();
    ASSERT_EQ(maybe_scene_ids.value().size(), 1u);
    const auto scene_idx = maybe_scene_ids.value().front();

    // Index reported by the pinocchio collision model.
    const auto& collision_model = scene->getCollisionModel();
    ASSERT_TRUE(collision_model.existGeometryName(name));
    const auto pinocchio_idx = collision_model.getGeometryId(name);
    EXPECT_EQ(scene_idx, pinocchio_idx);

    // The geometry object at that index should report the expected parent frame and joint.
    const auto& geom_obj = collision_model.geometryObjects.at(pinocchio_idx);
    EXPECT_EQ(geom_obj.name, name);

    const auto maybe_frame_id = scene->getFrameId(expected_parent_frame);
    ASSERT_TRUE(maybe_frame_id.has_value()) << maybe_frame_id.error();
    const auto expected_frame_id = maybe_frame_id.value();
    const auto expected_joint_id = scene->getModel().frames.at(expected_frame_id).parentJoint;
    EXPECT_EQ(geom_obj.parentFrame, expected_frame_id);
    EXPECT_EQ(geom_obj.parentJoint, expected_joint_id);
  };

  Eigen::Matrix4d tform = Eigen::Matrix4d::Identity();

  // Add 3 boxes parented to "universe".
  for (size_t i = 0; i < box_names.size(); ++i) {
    tform(2, 3) = 1.0 + 0.1 * static_cast<double>(i);
    const auto add_result =
        scene->addBoxGeometry(box_names[i], "universe", Box(0.1, 0.1, 0.1), tform, color);
    ASSERT_TRUE(add_result.has_value()) << add_result.error();
  }
  for (const auto& name : box_names) {
    verify_geometry(name, "universe");
  }

  // Remove all boxes and re-add them. The internal index map must be re-shifted on each removal
  // to stay in sync with pinocchio, which renumbers indices after removals.
  for (const auto& name : box_names) {
    const auto remove_result = scene->removeGeometry(name);
    ASSERT_TRUE(remove_result.has_value()) << remove_result.error();
  }
  for (size_t i = 0; i < box_names.size(); ++i) {
    tform(2, 3) = 1.0 + 0.1 * static_cast<double>(i);
    const auto add_result =
        scene->addBoxGeometry(box_names[i], "universe", Box(0.1, 0.1, 0.1), tform, color);
    ASSERT_TRUE(add_result.has_value()) << add_result.error();
  }
  for (const auto& name : box_names) {
    verify_geometry(name, "universe");
  }

  // Reparent each box to "tool0".
  for (const auto& name : box_names) {
    const auto update_result = scene->updateGeometryPlacement(name, "tool0", tform);
    ASSERT_TRUE(update_result.has_value()) << update_result.error();
  }
  for (const auto& name : box_names) {
    verify_geometry(name, "tool0");
  }
}

// wrist_3_link, ee_link, and tool0 share wrist_3_joint. ee_link and tool0 are fixed-joint frames
// that Pinocchio folds into the joint, so they differ only by Model::frames[...].placement.
TEST_F(RoboPlanSceneTest, TestGeometryPlacementIsRelativeToParentFrame) {
  Eigen::VectorXd q(6);
  q << 0.1, -1.2, 0.8, -0.9, -1.5, 0.3;

  Eigen::Matrix4d parent_T_box = Eigen::Matrix4d::Identity();
  parent_T_box.block<3, 1>(0, 3) = Eigen::Vector3d(0.01, 0.02, 0.15);
  Eigen::Matrix4d world_T_box = Eigen::Matrix4d::Identity();
  world_T_box(2, 3) = 2.0;
  const Eigen::Vector4d color(0.5, 0.5, 0.5, 1.0);

  // Per frame: one box added directly, and one added to "universe" (identity frame placement)
  // and then reparented onto the frame.
  const std::vector<std::string> frames = {"wrist_3_link", "ee_link", "tool0"};
  for (const auto& frame : frames) {
    const auto add_result =
        scene->addBoxGeometry("add_" + frame, frame, Box(0.02, 0.02, 0.02), parent_T_box, color);
    ASSERT_TRUE(add_result.has_value()) << add_result.error();

    const auto universe_result = scene->addBoxGeometry("update_" + frame, "universe",
                                                       Box(0.02, 0.02, 0.02), world_T_box, color);
    ASSERT_TRUE(universe_result.has_value()) << universe_result.error();
    Eigen::Matrix4d tform = parent_T_box;
    const auto update_result = scene->updateGeometryPlacement("update_" + frame, frame, tform);
    ASSERT_TRUE(update_result.has_value()) << update_result.error();
  }

  scene->computeCollisionDistances(q);

  for (const auto& frame : frames) {
    const Eigen::Matrix4d expected = scene->forwardKinematics(q, frame) * parent_T_box;
    for (const std::string prefix : {"add_", "update_"}) {
      const auto box_idx = scene->getCollisionModel().getGeometryId(prefix + frame);
      const Eigen::Matrix4d actual =
          scene->getCollisionData().oMg.at(box_idx).toHomogeneousMatrix();
      EXPECT_TRUE(actual.isApprox(expected, kTolerance))
          << "geometry '" << prefix + frame << "'\nexpected:\n"
          << expected << "\nactual:\n"
          << actual;
    }
  }
}

TEST_F(RoboPlanSceneTest, TestCollisionForMeshGeometry) {
  // Nominally, this configuration is collision free.
  Eigen::VectorXd q(6);
  q << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  ASSERT_FALSE(scene->hasCollisions(q));

  const auto color = Eigen::Vector4d(0.5, 0.5, 0.5, 0.5);

  // Resolve mesh paths from the example models package.
  const auto model_prefix = example_models::get_package_models_dir();
  const auto stl_path = model_prefix / "ur_robot_model" / "meshes" / "collision" / "wrist3.stl";
  const auto dae_path = model_prefix / "ur_robot_model" / "meshes" / "visual" / "wrist3.dae";

  // Place both meshes overlapping the robot base so they are in collision.
  Eigen::Matrix4d in_collision_tform = Eigen::Matrix4d::Identity();

  const auto add_stl_result = scene->addMeshGeometry("test_stl_mesh", "universe", Mesh(stl_path),
                                                     in_collision_tform, color);
  ASSERT_TRUE(add_stl_result.has_value()) << add_stl_result.error();
  ASSERT_TRUE(scene->hasCollisions(q));

  const auto add_dae_result = scene->addMeshGeometry("test_dae_mesh", "universe", Mesh(dae_path),
                                                     in_collision_tform, color);
  ASSERT_TRUE(add_dae_result.has_value()) << add_dae_result.error();
  ASSERT_TRUE(scene->hasCollisions(q));

  // Move both meshes away from the robot so they are no longer in collision.
  Eigen::Matrix4d collision_free_tform = Eigen::Matrix4d::Identity();
  collision_free_tform(0, 3) = 5.0;
  const auto move_stl_result =
      scene->updateGeometryPlacement("test_stl_mesh", "universe", collision_free_tform);
  ASSERT_TRUE(move_stl_result.has_value()) << move_stl_result.error();

  collision_free_tform(0, 3) = -5.0;
  const auto move_dae_result =
      scene->updateGeometryPlacement("test_dae_mesh", "universe", collision_free_tform);
  ASSERT_TRUE(move_dae_result.has_value()) << move_dae_result.error();

  ASSERT_FALSE(scene->hasCollisions(q));
}

TEST_F(RoboPlanSceneTest, TestCollisionForOcTreeGeometry) {
  // Nominally, this configuration is collision free.
  Eigen::VectorXd q(6);
  q << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  ASSERT_FALSE(scene->hasCollisions(q));

  const auto color = Eigen::Vector4d(0.5, 0.5, 0.5, 0.5);

  auto octree_geometry = createPointcloud();

  Eigen::Matrix4d octree_tform = Eigen::Matrix4d::Identity();
  octree_tform(0, 3) = 1.0;  // x position

  const auto add_octree_result =
      scene->addOcTreeGeometry("test_octree", "universe", octree_geometry, octree_tform, color);
  ASSERT_TRUE(add_octree_result.has_value()) << add_octree_result.error();

  ASSERT_FALSE(scene->hasCollisions(q));  // should still be collision free

  // Now move one of the collision objects to be in collision.
  octree_tform(0, 3) = 0.0;
  const auto move_octree_result =
      scene->updateGeometryPlacement("test_octree", "universe", octree_tform);

  ASSERT_TRUE(move_octree_result.has_value()) << move_octree_result.error();
  ASSERT_TRUE(scene->hasCollisions(q));
}

TEST_F(RoboPlanSceneTest, TestSetCollisionsForOcTree) {
  // Nominally, this configuration is collision free.
  Eigen::VectorXd q(6);
  q << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  ASSERT_FALSE(scene->hasCollisions(q));

  const auto color = Eigen::Vector4d(0.5, 0.5, 0.5, 0.5);

  auto octree_geometry = createPointcloud();

  Eigen::Matrix4d octree_tform = Eigen::Matrix4d::Identity();
  octree_tform(0, 3) = 0.6;  // x position

  const auto add_octree_result =
      scene->addOcTreeGeometry("test_octree", "universe", octree_geometry, octree_tform, color);
  ASSERT_TRUE(add_octree_result.has_value()) << add_octree_result.error();

  ASSERT_TRUE(scene->hasCollisions(q));  // should be in collision

  // Disable the collision pair for the offending bodies.
  const auto remove_collision_result = scene->setCollisions("forearm_link", "test_octree", false);
  ASSERT_TRUE(remove_collision_result.has_value()) << remove_collision_result.error();
  ASSERT_FALSE(scene->hasCollisions(q));

  // Now re-add the collision pair, which should re-enable collision.
  const auto add_collision_result = scene->setCollisions("test_octree", "forearm_link", true);
  ASSERT_TRUE(add_collision_result.has_value()) << add_collision_result.error();
  ASSERT_TRUE(scene->hasCollisions(q));

  // Add an invalid collision pair and check for errors.
  const auto bad_set_collision_result =
      scene->setCollisions("nonexistent_link", "test_octree", true);
  ASSERT_FALSE(bad_set_collision_result.has_value());
  ASSERT_EQ(bad_set_collision_result.error(),
            "Could not set collisions: Could not get collision geometry IDs: Frame name "
            "'nonexistent_link' not found in frame_map_.");
}

TEST_F(RoboPlanSceneTest, TestSetCollisions) {
  // Nominally, this configuration is collision free.
  Eigen::VectorXd q(6);
  q << 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
  ASSERT_FALSE(scene->hasCollisions(q));

  // Add a collision object such that the configuration is in collision.
  Eigen::Matrix4d sphere_tform = Eigen::Matrix4d::Identity();
  sphere_tform(0, 3) = 0.6;  // x position, enough to collide with forearm_link.
  const auto add_sphere_result = scene->addSphereGeometry(
      "test_sphere", "universe", Sphere(0.1), sphere_tform, Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(scene->hasCollisions(q));

  // Disable the collision pair for the offending bodies.
  const auto remove_collision_result = scene->setCollisions("forearm_link", "test_sphere", false);
  ASSERT_TRUE(remove_collision_result.has_value()) << remove_collision_result.error();
  ASSERT_FALSE(scene->hasCollisions(q));

  // Now re-add the collision pair, which should re-enable collision.
  const auto add_collision_result = scene->setCollisions("test_sphere", "forearm_link", true);
  ASSERT_TRUE(add_collision_result.has_value()) << add_collision_result.error();
  ASSERT_TRUE(scene->hasCollisions(q));

  // Add an invalid collision pair and check for errors.
  const auto bad_set_collision_result =
      scene->setCollisions("nonexistent_link", "test_sphere", true);
  ASSERT_FALSE(bad_set_collision_result.has_value());
  ASSERT_EQ(bad_set_collision_result.error(),
            "Could not set collisions: Could not get collision geometry IDs: Frame name "
            "'nonexistent_link' not found in frame_map_.");
}

TEST_F(RoboPlanSceneTest, TestGetCollidingPairs) {
  Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  ASSERT_TRUE(scene->getCollidingPairs(q).empty());

  // The sphere comes after forearm_link in the collision model but its name sorts before it, so
  // the pair has to be reordered.
  Eigen::Matrix4d sphere_tform = Eigen::Matrix4d::Identity();
  sphere_tform(0, 3) = 0.6;  // x position, enough to collide with forearm_link.
  ASSERT_TRUE(scene
                  ->addSphereGeometry("a_sphere", "universe", Sphere(0.1), sphere_tform,
                                      Eigen::Vector4d(0.5, 0.5, 0.5, 0.5))
                  .has_value());

  const auto pairs = scene->getCollidingPairs(q);
  const std::pair<std::string, std::string> sphere_pair{"a_sphere", "forearm_link"};
  EXPECT_THAT(pairs, testing::Contains(sphere_pair));
  for (const auto& [body1, body2] : pairs) {
    EXPECT_LE(body1, body2);
  }
  EXPECT_TRUE(std::is_sorted(pairs.begin(), pairs.end()));
  EXPECT_EQ(std::adjacent_find(pairs.begin(), pairs.end()), pairs.end());

  // The pairs can be passed to setCollisions as they are.
  ASSERT_TRUE(scene->setCollisions(pairs, false).has_value());
  EXPECT_FALSE(scene->hasCollisions(q));
  EXPECT_TRUE(scene->getCollidingPairs(q).empty());
}

TEST_F(RoboPlanSceneTest, TestCollidingPairToString) {
  EXPECT_EQ(collidingPairToString({"forearm_link", "test_sphere"}), "forearm_link <-> test_sphere");
}

bool hasCollisionPair(Scene& scene, const std::string& body1, const std::string& body2) {
  const auto ids1 = scene.getCollisionGeometryIds(body1).value();
  const auto ids2 = scene.getCollisionGeometryIds(body2).value();
  const auto& collision_model = scene.getCollisionModel();
  for (const auto& pair : collision_model.collisionPairs) {
    for (const auto id1 : ids1) {
      for (const auto id2 : ids2) {
        if ((pair.first == id1 && pair.second == id2) ||
            (pair.first == id2 && pair.second == id1)) {
          return true;
        }
      }
    }
  }
  return false;
}

TEST_F(RoboPlanSceneTest, TestAllowAdjacentLinkCollisions) {
  Scene scene_no_srdf("test_scene", loadUrdfSceneDescription(urdf_path, package_paths));

  ASSERT_TRUE(hasCollisionPair(scene_no_srdf, "base_link", "shoulder_link"));
  ASSERT_TRUE(hasCollisionPair(scene_no_srdf, "shoulder_link", "upper_arm_link"));

  const auto result = scene_no_srdf.allowAdjacentLinkCollisions();
  ASSERT_TRUE(result.has_value()) << result.error();

  EXPECT_FALSE(hasCollisionPair(scene_no_srdf, "base_link", "shoulder_link"));
  EXPECT_FALSE(hasCollisionPair(scene_no_srdf, "shoulder_link", "upper_arm_link"));
  // Non-adjacent links should still be checked.
  EXPECT_TRUE(hasCollisionPair(scene_no_srdf, "base_link", "forearm_link"));
}

TEST_F(RoboPlanSceneTest, TestSetCollisionsLeavesSceneUnchangedOnError) {
  const auto add_result =
      scene->addBoxGeometry("cube", "universe", Box(0.05, 0.05, 0.05), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(add_result.has_value()) << add_result.error();

  const auto result =
      scene->setCollisions({{"cube", "wrist_3_link"}, {"cube", "nonexistent_link"}}, false);
  ASSERT_FALSE(result.has_value());
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_3_link"));
}

// A 1 x 1 x 0.1 m table away from the robot, and a 0.1 m cube resting 1 cm into it: neither moves
// with q, so their pair is in collision at every configuration.
void addTableAndCube(Scene& scene, const std::vector<std::string>& cube_allowed_collision_bodies) {
  const Eigen::Vector4d color(0.5, 0.5, 0.5, 0.5);
  Eigen::Matrix4d table_tform = Eigen::Matrix4d::Identity();
  table_tform.col(3).head<3>() << 2.0, 0.0, 0.5;
  const auto add_table_result =
      scene.addBoxGeometry("table", "universe", Box(1.0, 1.0, 0.1), table_tform, color);
  ASSERT_TRUE(add_table_result.has_value()) << add_table_result.error();

  Eigen::Matrix4d cube_tform = Eigen::Matrix4d::Identity();
  cube_tform.col(3).head<3>() << 2.2, 0.0, 0.59;
  const auto add_cube_result = scene.addBoxGeometry(
      "cube", "universe", Box(0.1, 0.1, 0.1), cube_tform, color, cube_allowed_collision_bodies);
  ASSERT_TRUE(add_cube_result.has_value()) << add_cube_result.error();
}

TEST_F(RoboPlanSceneTest, TestAddGeometryPairsWithEverythingByDefault) {
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  addTableAndCube(*scene, {});

  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "table"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "base_link"));
  EXPECT_TRUE(scene->hasCollisions(q));
}

TEST_F(RoboPlanSceneTest, TestAddGeometryWithAllowedCollisionBodies) {
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  // An added object and a model frame.
  addTableAndCube(*scene, {"table", "base_link"});

  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "table"));
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "base_link"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "forearm_link"));
  EXPECT_FALSE(scene->hasCollisions(q));

  // As if disabled with setCollisions, the pair can be enabled again.
  const auto enable_result = scene->setCollisions("cube", "table", true);
  ASSERT_TRUE(enable_result.has_value()) << enable_result.error();
  EXPECT_TRUE(scene->hasCollisions(q));
}

TEST_F(RoboPlanSceneTest, TestCloneIsIndependent) {
  const Eigen::VectorXd q = Eigen::VectorXd::Zero(6);
  addTableAndCube(*scene, {"table", "base_link"});
  scene->setRngSeed(1234);

  auto clone = scene->clone("clone");
  EXPECT_EQ(clone->getName(), "clone");
  EXPECT_EQ(scene->clone()->getName(), "test_scene");
  EXPECT_FALSE(clone->hasCollisions(q));  // Disabled pairs are carried over.
  EXPECT_THAT(clone->randomPositions(), ContainerEq(scene->randomPositions()));

  // Changes to the clone don't affect the original.
  const auto enable_result = clone->setCollisions("cube", "table", true);
  ASSERT_TRUE(enable_result.has_value()) << enable_result.error();
  EXPECT_TRUE(clone->hasCollisions(q));
  EXPECT_FALSE(scene->hasCollisions(q));

  // The clone doesn't reference the original's collision data.
  scene.reset();
  EXPECT_TRUE(clone->hasCollisions(q));
}

TEST_F(RoboPlanSceneTest, TestCenterOfMassConstraint) {
  std::shared_ptr<Scene> shared_scene = std::move(scene);
  const Eigen::VectorXd q{{0.3, -1.2, 1.0, -0.4, 0.5, 0.1}};
  const double inf = std::numeric_limits<double>::infinity();

  // The Jacobian matches finite differences of the center of mass.
  CenterOfMassConstraint free(shared_scene, "arm", Eigen::Vector3d::Constant(-inf),
                              Eigen::Vector3d::Constant(inf));
  Eigen::VectorXd error(3);
  Eigen::MatrixXd jacobian(3, 6);
  CenterOfMassConstraint pinned(shared_scene, "arm", Eigen::Vector3d::Zero(),
                                Eigen::Vector3d::Zero());
  pinned.computeErrorAndJacobian(q, error, jacobian);
  const Eigen::Vector3d com = free.computeCenterOfMass(q);
  EXPECT_TRUE(error.isApprox(com));
  const double step = 1.0e-6;
  for (int i = 0; i < 6; ++i) {
    Eigen::VectorXd q_step = q;
    q_step(i) += step;
    EXPECT_LT(((free.computeCenterOfMass(q_step) - com) / step - jacobian.col(i)).norm(), 1.0e-5);
  }
  EXPECT_TRUE(free.satisfies(q));
  EXPECT_FALSE(pinned.satisfies(q));

  // Projection brings the center of mass into a box it starts outside of.
  const Eigen::Vector3d lower(com.x() + 0.05, -inf, -inf);
  const Eigen::Vector3d upper(com.x() + 0.10, inf, inf);
  auto constraint = std::make_shared<CenterOfMassConstraint>(shared_scene, "arm", lower, upper);
  EXPECT_FALSE(constraint->satisfies(q));
  ConstraintProjector projector(shared_scene, "arm", {constraint});
  Eigen::VectorXd q_projected = q;
  ASSERT_TRUE(projector.project(q_projected));
  EXPECT_TRUE(constraint->satisfies(q_projected));

  // The support polygon is the convex hull of the contact points, shrunk by the margin.
  Eigen::MatrixX2d contact_points(5, 2);
  contact_points << 0.0, 0.0, 1.0, 0.0, 0.5, 0.5, 1.0, 1.0, 0.0, 1.0;
  const auto [A, b] = computeSupportPolygon(contact_points, 0.1);
  ASSERT_EQ(b.size(), 4);
  EXPECT_TRUE((A * Eigen::Vector2d(0.5, 0.5) - b).isApprox(Eigen::Vector4d::Constant(-0.4)));
  EXPECT_THROW(computeSupportPolygon(contact_points.topRows(2)), std::runtime_error);

  // Projection brings the center of mass into a polygon it starts outside of.
  contact_points.resize(3, 2);
  contact_points << 0.04, -0.1, 0.04, 0.1, 0.3, 0.0;
  contact_points.rowwise() += com.head<2>().transpose();
  auto polygon_constraint =
      std::make_shared<CenterOfMassConstraint>(shared_scene, "arm", contact_points, 0.01);
  EXPECT_FALSE(polygon_constraint->satisfies(q));
  ConstraintProjector polygon_projector(shared_scene, "arm", {polygon_constraint});
  q_projected = q;
  ASSERT_TRUE(polygon_projector.project(q_projected));
  EXPECT_GE(polygon_constraint->computeCenterOfMass(q_projected).x(), com.x() + 0.05 - 1.0e-3);
}

TEST_F(RoboPlanSceneTest, TestAddGeometryWithUnknownAllowedBodyLeavesSceneUnchanged) {
  const auto& collision_model = scene->getCollisionModel();
  const auto num_geoms = collision_model.ngeoms;
  const auto num_pairs = collision_model.collisionPairs.size();

  const auto result =
      scene->addBoxGeometry("cube", "universe", Box(0.1, 0.1, 0.1), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5), {"nonexistent_link"});
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error(), "Failed to add 'cube': Could not get collision geometry IDs: Frame "
                            "name 'nonexistent_link' not found in frame_map_.");
  EXPECT_EQ(collision_model.ngeoms, num_geoms);
  EXPECT_EQ(collision_model.collisionPairs.size(), num_pairs);
  EXPECT_FALSE(scene->getCollisionGeometryIds("cube").has_value());

  // The name is still free.
  const auto readd_result =
      scene->addBoxGeometry("cube", "universe", Box(0.1, 0.1, 0.1), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  EXPECT_TRUE(readd_result.has_value()) << readd_result.error();
}

TEST_F(RoboPlanSceneTest, TestAddGeometryWithFrameNameIsRejected) {
  const auto& collision_model = scene->getCollisionModel();
  const auto num_geoms = collision_model.ngeoms;
  const auto num_pairs = collision_model.collisionPairs.size();
  const auto forearm_ids = scene->getCollisionGeometryIds("forearm_link").value();
  ASSERT_FALSE(forearm_ids.empty());

  // An object named like a robot frame would shadow that frame in getCollisionGeometryIds, and so
  // in allowed_collision_bodies and setCollisions.
  const auto result =
      scene->addSphereGeometry("forearm_link", "universe", Sphere(0.1), Eigen::Matrix4d::Identity(),
                               Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_FALSE(result.has_value());
  EXPECT_EQ(result.error(), "Object 'forearm_link' has the same name as a frame in the model. "
                            "Cannot add.");
  EXPECT_EQ(collision_model.ngeoms, num_geoms);
  EXPECT_EQ(collision_model.collisionPairs.size(), num_pairs);

  // The frame name still resolves to the robot's own geometry.
  EXPECT_THAT(scene->getCollisionGeometryIds("forearm_link").value(), ContainerEq(forearm_ids));
}

TEST_F(RoboPlanSceneTest, TestDetachKeepsThePairsExcludedOnAdd) {
  addTableAndCube(*scene, {"table"});

  ASSERT_TRUE(scene->attachObject("cube", "wrist_3_link").has_value());
  ASSERT_TRUE(scene->detachObject("cube").has_value());

  // detachObject restores only what attachObject disabled.
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "table"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_3_link"));
}

TEST_F(RoboPlanSceneTest, TestAttachDetachObject) {
  const auto add_result =
      scene->addBoxGeometry("cube", "universe", Box(0.05, 0.05, 0.05), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(add_result.has_value()) << add_result.error();
  EXPECT_FALSE(scene->isObjectAttached("cube"));

  const auto attach_result = scene->attachObject("cube", "tool0", {"wrist_3_link", "wrist_2_link"});
  ASSERT_TRUE(attach_result.has_value()) << attach_result.error();
  EXPECT_TRUE(scene->isObjectAttached("cube"));
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "tool0"));
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "wrist_3_link"));
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "wrist_2_link"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "base_link"));

  const auto detach_result = scene->detachObject("cube");
  ASSERT_TRUE(detach_result.has_value()) << detach_result.error();
  EXPECT_FALSE(scene->isObjectAttached("cube"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "tool0"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_3_link"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_2_link"));
}

TEST_F(RoboPlanSceneTest, TestAttachDetachPreservesWorldPose) {
  Eigen::VectorXd q_attach(6);
  q_attach << 0.1, -1.2, 0.8, -0.9, -1.5, 0.3;
  Eigen::VectorXd q_detach(6);
  q_detach << -0.4, -1.0, 1.2, -0.5, -1.0, 0.8;

  Eigen::Matrix4d world_T_cube = Eigen::Matrix4d::Identity();
  world_T_cube.block<3, 1>(0, 3) = Eigen::Vector3d(0.3, 0.2, 0.5);
  const auto add_result = scene->addBoxGeometry("cube", "universe", Box(0.05, 0.05, 0.05),
                                                world_T_cube, Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(add_result.has_value()) << add_result.error();
  const auto cube_idx = scene->getCollisionModel().getGeometryId("cube");
  const auto get_cube_pose = [&](const Eigen::VectorXd& q) -> Eigen::Matrix4d {
    scene->computeCollisionDistances(q);
    return scene->getCollisionData().oMg.at(cube_idx).toHomogeneousMatrix();
  };

  // Without a transform, the cube stays where it is and then moves with the arm.
  scene->setJointPositions(q_attach);
  const auto attach_result = scene->attachObject("cube", "tool0");
  ASSERT_TRUE(attach_result.has_value()) << attach_result.error();
  EXPECT_TRUE(get_cube_pose(q_attach).isApprox(world_T_cube, kTolerance));

  const Eigen::Matrix4d tool0_T_cube =
      scene->forwardKinematics(q_attach, "tool0").inverse() * world_T_cube;
  const Eigen::Matrix4d world_T_cube_detached =
      scene->forwardKinematics(q_detach, "tool0") * tool0_T_cube;
  EXPECT_TRUE(get_cube_pose(q_detach).isApprox(world_T_cube_detached, kTolerance));

  // Once detached, the cube stays where it was released regardless of the arm.
  scene->setJointPositions(q_detach);
  const auto detach_result = scene->detachObject("cube");
  ASSERT_TRUE(detach_result.has_value()) << detach_result.error();
  EXPECT_EQ(scene->getCollisionModel().geometryObjects.at(cube_idx).parentFrame,
            scene->getFrameId("universe").value());
  EXPECT_TRUE(get_cube_pose(q_attach).isApprox(world_T_cube_detached, kTolerance));

  // An explicit transform is relative to the parent frame.
  Eigen::Matrix4d grasp_tform = Eigen::Matrix4d::Identity();
  grasp_tform(2, 3) = 0.1;
  const auto reattach_result = scene->attachObject("cube", "tool0", {}, grasp_tform);
  ASSERT_TRUE(reattach_result.has_value()) << reattach_result.error();
  EXPECT_TRUE(get_cube_pose(q_attach).isApprox(
      scene->forwardKinematics(q_attach, "tool0") * grasp_tform, kTolerance));
}

TEST_F(RoboPlanSceneTest, TestDetachRestoresOnlyWhatAttachDisabled) {
  const auto add_result =
      scene->addBoxGeometry("cube", "universe", Box(0.05, 0.05, 0.05), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(add_result.has_value()) << add_result.error();

  // This pair was disabled before the attach, so detaching must leave it disabled.
  const auto disable_result = scene->setCollisions("cube", "wrist_2_link", false);
  ASSERT_TRUE(disable_result.has_value()) << disable_result.error();

  const auto attach_result = scene->attachObject("cube", "tool0", {"wrist_2_link", "wrist_3_link"});
  ASSERT_TRUE(attach_result.has_value()) << attach_result.error();
  const auto detach_result = scene->detachObject("cube");
  ASSERT_TRUE(detach_result.has_value()) << detach_result.error();

  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "wrist_2_link"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_3_link"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "tool0"));
}

TEST_F(RoboPlanSceneTest, TestAttachDetachErrors) {
  const auto add_result =
      scene->addBoxGeometry("cube", "universe", Box(0.05, 0.05, 0.05), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(add_result.has_value()) << add_result.error();

  // Only objects added to the scene can be attached, not robot geometry.
  const auto robot_result = scene->attachObject("wrist_3_link", "tool0");
  ASSERT_FALSE(robot_result.has_value());
  EXPECT_EQ(robot_result.error(), "Could not find object 'wrist_3_link' to attach.");

  const auto detach_result = scene->detachObject("cube");
  ASSERT_FALSE(detach_result.has_value());
  EXPECT_EQ(detach_result.error(), "Object 'cube' is not attached. Cannot detach.");

  const auto reparent_result = scene->reparentAttachedObject("cube", "tool0");
  ASSERT_FALSE(reparent_result.has_value());
  EXPECT_EQ(reparent_result.error(), "Object 'cube' is not attached. Cannot reparent.");

  // A bad allowed collision body fails without disabling any pairs or attaching the object.
  const auto bad_body_result =
      scene->attachObject("cube", "tool0", {"wrist_3_link", "nonexistent_link"});
  ASSERT_FALSE(bad_body_result.has_value());
  EXPECT_EQ(bad_body_result.error(),
            "Could not attach object 'cube': Could not get collision geometry IDs: Frame name "
            "'nonexistent_link' not found in frame_map_.");
  EXPECT_FALSE(scene->isObjectAttached("cube"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "tool0"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_3_link"));

  const auto attach_result = scene->attachObject("cube", "tool0");
  ASSERT_TRUE(attach_result.has_value()) << attach_result.error();
  const auto attach_twice_result = scene->attachObject("cube", "wrist_3_link");
  ASSERT_FALSE(attach_twice_result.has_value());
  EXPECT_EQ(attach_twice_result.error(),
            "Object 'cube' is already attached. Use reparentAttachedObject to move it.");
}

TEST_F(RoboPlanSceneTest, TestReparentAttachedObject) {
  const auto add_result =
      scene->addBoxGeometry("cube", "universe", Box(0.05, 0.05, 0.05), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(add_result.has_value()) << add_result.error();

  const auto attach_result = scene->attachObject("cube", "tool0", {"wrist_3_link"});
  ASSERT_TRUE(attach_result.has_value()) << attach_result.error();
  const auto reparent_result =
      scene->reparentAttachedObject("cube", "wrist_1_link", {"wrist_3_link"});
  ASSERT_TRUE(reparent_result.has_value()) << reparent_result.error();

  EXPECT_TRUE(scene->isObjectAttached("cube"));
  EXPECT_EQ(scene->getCollisionModel()
                .geometryObjects.at(scene->getCollisionModel().getGeometryId("cube"))
                .parentFrame,
            scene->getFrameId("wrist_1_link").value());
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "tool0"));
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "wrist_1_link"));
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "wrist_3_link"));

  // The pair shared by both attachments is still owned by the attachment, so it is restored.
  const auto detach_result = scene->detachObject("cube");
  ASSERT_TRUE(detach_result.has_value()) << detach_result.error();
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_1_link"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "wrist_3_link"));
}

TEST_F(RoboPlanSceneTest, TestMutatorsRejectAttachedObjects) {
  const auto add_result =
      scene->addBoxGeometry("cube", "universe", Box(0.05, 0.05, 0.05), Eigen::Matrix4d::Identity(),
                            Eigen::Vector4d(0.5, 0.5, 0.5, 0.5));
  ASSERT_TRUE(add_result.has_value()) << add_result.error();
  const auto attach_result = scene->attachObject("cube", "tool0");
  ASSERT_TRUE(attach_result.has_value()) << attach_result.error();

  Eigen::Matrix4d tform = Eigen::Matrix4d::Identity();
  const auto update_result = scene->updateGeometryPlacement("cube", "universe", tform);
  ASSERT_FALSE(update_result.has_value());
  EXPECT_EQ(update_result.error(),
            "Object 'cube' is attached. Use reparentAttachedObject to move it.");

  const auto remove_result = scene->removeGeometry("cube");
  ASSERT_FALSE(remove_result.has_value());
  EXPECT_EQ(remove_result.error(), "Object 'cube' is attached. Call detachObject first.");

  const auto detach_result = scene->detachObject("cube");
  ASSERT_TRUE(detach_result.has_value()) << detach_result.error();
  const auto update_after_detach = scene->updateGeometryPlacement("cube", "universe", tform);
  EXPECT_TRUE(update_after_detach.has_value()) << update_after_detach.error();
  const auto remove_after_detach = scene->removeGeometry("cube");
  EXPECT_TRUE(remove_after_detach.has_value()) << remove_after_detach.error();
}

TEST_F(RoboPlanSceneTest, TestRemovingAllowedCollisionBodyKeepsAttachmentConsistent) {
  const auto color = Eigen::Vector4d(0.5, 0.5, 0.5, 0.5);
  for (const std::string name : {"cube", "tray", "lid"}) {
    const auto add_result = scene->addBoxGeometry(name, "universe", Box(0.05, 0.05, 0.05),
                                                  Eigen::Matrix4d::Identity(), color);
    ASSERT_TRUE(add_result.has_value()) << add_result.error();
  }

  const auto attach_result = scene->attachObject("cube", "tool0", {"tray", "lid"});
  ASSERT_TRUE(attach_result.has_value()) << attach_result.error();

  // Removing "tray" shifts the index of "lid", which the attachment must follow.
  const auto remove_result = scene->removeGeometry("tray");
  ASSERT_TRUE(remove_result.has_value()) << remove_result.error();
  EXPECT_FALSE(hasCollisionPair(*scene, "cube", "lid"));

  const auto detach_result = scene->detachObject("cube");
  ASSERT_TRUE(detach_result.has_value()) << detach_result.error();
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "lid"));
  EXPECT_TRUE(hasCollisionPair(*scene, "cube", "tool0"));
}

TEST_F(RoboPlanSceneTest, TestPositionLimitsVector) {
  Eigen::VectorXd expected_lower_limits(6);
  expected_lower_limits << -3.14159, -3.14159, -3.14159, -3.14159, -3.14159, -3.14159;
  Eigen::VectorXd expected_upper_limits(6);
  expected_upper_limits << 3.14159, 3.14159, 3.14159, 3.14159, 3.14159, 3.14159;

  // Default group (all joints)
  auto maybe_position_limits = scene->getPositionLimitVectors();
  ASSERT_TRUE(maybe_position_limits.has_value());
  const auto& [lower_limits, upper_limits] = maybe_position_limits.value();
  EXPECT_TRUE(lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(upper_limits.isApprox(expected_upper_limits, kTolerance));

  // Specific group (in this case, it's the same as all joints).
  maybe_position_limits = scene->getPositionLimitVectors("arm");
  ASSERT_TRUE(maybe_position_limits.has_value());
  const auto& [group_lower_limits, group_upper_limits] = maybe_position_limits.value();
  EXPECT_TRUE(group_lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(group_upper_limits.isApprox(expected_upper_limits, kTolerance));
}

TEST_F(RoboPlanSceneTest, TestVelocityLimitsVector) {
  Eigen::VectorXd expected_lower_limits(6);
  expected_lower_limits << -3.15, -3.15, -3.15, -3.2, -3.2, -3.2;
  Eigen::VectorXd expected_upper_limits(6);
  expected_upper_limits << 3.15, 3.15, 3.15, 3.2, 3.2, 3.2;

  // Default group (all joints)
  auto maybe_velocity_limits = scene->getVelocityLimitVectors();
  ASSERT_TRUE(maybe_velocity_limits.has_value());
  const auto& [lower_limits, upper_limits] = maybe_velocity_limits.value();
  EXPECT_TRUE(lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(upper_limits.isApprox(expected_upper_limits, kTolerance));

  // Specific group (in this case, it's the same as all joints).
  maybe_velocity_limits = scene->getVelocityLimitVectors("arm");
  ASSERT_TRUE(maybe_velocity_limits.has_value());
  const auto& [group_lower_limits, group_upper_limits] = maybe_velocity_limits.value();
  EXPECT_TRUE(group_lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(group_upper_limits.isApprox(expected_upper_limits, kTolerance));
}

TEST_F(RoboPlanSceneTest, TestAccelerationLimitsVector) {
  Eigen::VectorXd expected_lower_limits(6);
  expected_lower_limits << -5.0, -5.0, -5.0, -5.0, -5.0, -5.0;
  Eigen::VectorXd expected_upper_limits(6);
  expected_upper_limits << 5.0, 5.0, 5.0, 5.0, 5.0, 5.0;

  // Default group (all joints)
  auto maybe_acceleration_limits = scene->getAccelerationLimitVectors();
  ASSERT_TRUE(maybe_acceleration_limits.has_value());
  const auto& [lower_limits, upper_limits] = maybe_acceleration_limits.value();
  EXPECT_TRUE(lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(upper_limits.isApprox(expected_upper_limits, kTolerance));

  // Specific group (in this case, it's the same as all joints).
  maybe_acceleration_limits = scene->getAccelerationLimitVectors("arm");
  ASSERT_TRUE(maybe_acceleration_limits.has_value());
  const auto& [group_lower_limits, group_upper_limits] = maybe_acceleration_limits.value();
  EXPECT_TRUE(group_lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(group_upper_limits.isApprox(expected_upper_limits, kTolerance));
}

TEST_F(RoboPlanSceneTest, TestJerkLimitsVector) {
  Eigen::VectorXd expected_lower_limits(6);
  expected_lower_limits << -10.0, -10.0, -10.0, -10.0, -10.0, -10.0;
  Eigen::VectorXd expected_upper_limits(6);
  expected_upper_limits << 10.0, 10.0, 10.0, 10.0, 10.0, 10.0;

  // Default group (all joints)
  auto maybe_jerk_limits = scene->getJerkLimitVectors();
  ASSERT_TRUE(maybe_jerk_limits.has_value());
  const auto& [lower_limits, upper_limits] = maybe_jerk_limits.value();
  EXPECT_TRUE(lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(upper_limits.isApprox(expected_upper_limits, kTolerance));

  // Specific group (in this case, it's the same as all joints).
  maybe_jerk_limits = scene->getJerkLimitVectors("arm");
  ASSERT_TRUE(maybe_jerk_limits.has_value());
  const auto& [group_lower_limits, group_upper_limits] = maybe_jerk_limits.value();
  EXPECT_TRUE(group_lower_limits.isApprox(expected_lower_limits, kTolerance));
  EXPECT_TRUE(group_upper_limits.isApprox(expected_upper_limits, kTolerance));
}

TEST_F(RoboPlanSceneTest, TestPositionLimitsOverrideFromYaml) {
  // Write a temporary YAML config that overrides the position limits of one joint.
  const auto tmp_config = std::filesystem::temp_directory_path() / "ur5_position_override.yaml";
  {
    std::ofstream out(tmp_config);
    out << "joint_limits:\n"
           "  shoulder_pan_joint:\n"
           "    min_position: [-1.0]\n"
           "    max_position: [1.0]\n";
  }

  const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
  Scene scene("override_scene", description);
  scene.importJointLimitsFromConfig(loadJointLimitsConfig(tmp_config));
  if (const auto imported = scene.importSrdf(loadTextFile(srdf_path)); !imported) {
    FAIL() << imported.error();
  }

  const auto maybe_joint_info = scene.getJointInfo("shoulder_pan_joint");
  ASSERT_TRUE(maybe_joint_info.has_value()) << maybe_joint_info.error();
  const auto& limits = maybe_joint_info.value().limits;
  ASSERT_EQ(limits.min_position.size(), 1u);
  EXPECT_NEAR(limits.min_position[0], -1.0, kTolerance);
  ASSERT_EQ(limits.max_position.size(), 1u);
  EXPECT_NEAR(limits.max_position[0], 1.0, kTolerance);

  // A non-overridden joint should keep its URDF limits.
  const auto maybe_other = scene.getJointInfo("elbow_joint");
  ASSERT_TRUE(maybe_other.has_value()) << maybe_other.error();
  EXPECT_NEAR(maybe_other.value().limits.min_position[0], -std::numbers::pi, kTolerance);
  EXPECT_NEAR(maybe_other.value().limits.max_position[0], std::numbers::pi, kTolerance);

  std::filesystem::remove(tmp_config);
}

TEST_F(RoboPlanSceneTest, TestPositionLimitsOverrideInfinityFromYaml) {
  // Confirm that yaml-cpp parses the YAML infinity spellings (.inf / -.inf) for an unbounded
  // position limit, and that they are normalized to the same lowest()/max() sentinels that
  // JointInfo uses for an unbounded limit by default.
  const auto tmp_config = std::filesystem::temp_directory_path() / "ur5_position_inf.yaml";
  {
    std::ofstream out(tmp_config);
    out << "joint_limits:\n"
           "  shoulder_pan_joint:\n"
           "    min_position: [-.inf]\n"
           "    max_position: [.inf]\n";
  }

  const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
  Scene scene("inf_scene", description);
  scene.importJointLimitsFromConfig(loadJointLimitsConfig(tmp_config));
  if (const auto imported = scene.importSrdf(loadTextFile(srdf_path)); !imported) {
    FAIL() << imported.error();
  }

  const auto maybe_joint_info = scene.getJointInfo("shoulder_pan_joint");
  ASSERT_TRUE(maybe_joint_info.has_value()) << maybe_joint_info.error();
  const auto& limits = maybe_joint_info.value().limits;
  ASSERT_EQ(limits.min_position.size(), 1u);
  EXPECT_TRUE(std::isfinite(limits.min_position[0]));
  EXPECT_EQ(limits.min_position[0], std::numeric_limits<double>::lowest());
  ASSERT_EQ(limits.max_position.size(), 1u);
  EXPECT_TRUE(std::isfinite(limits.max_position[0]));
  EXPECT_EQ(limits.max_position[0], std::numeric_limits<double>::max());

  std::filesystem::remove(tmp_config);
}

TEST_F(RoboPlanSceneTest, PinocchioSceneDescription) {
  const auto mjcf_path = std::filesystem::temp_directory_path() / "roboplan_scene_mjcf.xml";
  {
    std::ofstream out(mjcf_path);
    out << R"(<mujoco model="test_robot">
  <worldbody>
    <body name="base">
      <joint name="joint1" type="hinge" axis="0 0 1"/>
      <geom type="box" size="0.1 0.1 0.1"/>
    </body>
  </worldbody>
</mujoco>)";
  }

  Scene scene("mjcf_scene", loadMjcfModel(mjcf_path));
  EXPECT_EQ(scene.getModel().nq, 1);
  EXPECT_THAT(scene.getJointNames(), ContainerEq(std::vector<std::string>{"joint1"}));

  std::filesystem::remove(mjcf_path);
}

TEST_F(RoboPlanSceneTest, TestPositionLimitsOverrideWrongSizeThrows) {
  const auto tmp_config = std::filesystem::temp_directory_path() / "ur5_position_bad_size.yaml";
  {
    std::ofstream out(tmp_config);
    out << "joint_limits:\n"
           "  shoulder_pan_joint:\n"
           "    max_position: [1.0, 2.0]\n";  // joint nv is 1, so this is invalid.
  }

  EXPECT_THROW(
      {
        Scene scene("bad_size_scene", loadUrdfSceneDescription(urdf_path, package_paths));
        scene.importJointLimitsFromConfig(loadJointLimitsConfig(tmp_config));
      },
      std::runtime_error);

  std::filesystem::remove(tmp_config);
}

TEST_F(RoboPlanSceneTest, TestNamedJointStates) {
  const std::map<std::string, std::vector<double>> positions = {
      {"shoulder_pan_joint", {0.1}}, {"shoulder_lift_joint", {0.2}}, {"elbow_joint", {0.3}},
      {"wrist_1_joint", {0.4}},      {"wrist_2_joint", {0.5}},       {"wrist_3_joint", {0.6}}};
  const auto added = scene->addNamedJointState("arm", "home", positions);
  ASSERT_TRUE(added.has_value()) << added.error();

  const auto maybe_q = scene->getNamedJointStatePositions("arm", "home");
  ASSERT_TRUE(maybe_q.has_value()) << maybe_q.error();
  Eigen::VectorXd q_expected(6);
  q_expected << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6;
  EXPECT_TRUE(maybe_q->isApprox(q_expected, kTolerance));
  EXPECT_THAT(scene->getNamedJointStateNames()["arm"],
              ContainerEq(std::vector<std::string>{"home"}));

  // Re-adding the group clears its named joint states.
  ASSERT_TRUE(scene->addGroupFromChain("arm", "base_link", "tool0").has_value());
  EXPECT_FALSE(scene->getNamedJointState("arm", "home").has_value());

  ASSERT_TRUE(scene->addNamedJointState("arm", "home", positions).has_value());
  EXPECT_TRUE(scene->removeNamedJointState("arm", "home").has_value());
  EXPECT_FALSE(scene->removeNamedJointState("arm", "home").has_value());
  EXPECT_FALSE(scene->getNamedJointState("arm", "home").has_value());
}

TEST_F(RoboPlanSceneTest, TestNamedJointStatesDefaultGroup) {
  // The empty group name refers to the whole model, so every joint must be specified.
  std::map<std::string, std::vector<double>> positions = {
      {"shoulder_pan_joint", {0.1}}, {"shoulder_lift_joint", {0.2}}, {"elbow_joint", {0.3}},
      {"wrist_1_joint", {0.4}},      {"wrist_2_joint", {0.5}},       {"wrist_3_joint", {0.6}}};
  const auto added = scene->addNamedJointState("", "home", positions);
  ASSERT_TRUE(added.has_value()) << added.error();

  const auto maybe_q = scene->getNamedJointStatePositions("", "home");
  ASSERT_TRUE(maybe_q.has_value()) << maybe_q.error();
  Eigen::VectorXd q_expected(6);
  q_expected << 0.1, 0.2, 0.3, 0.4, 0.5, 0.6;
  EXPECT_TRUE(maybe_q->isApprox(q_expected, kTolerance));
  EXPECT_THAT(scene->getNamedJointStateNames()[""], ContainerEq(std::vector<std::string>{"home"}));

  positions.erase("elbow_joint");
  EXPECT_FALSE(scene->addNamedJointState("", "partial", positions).has_value());

  EXPECT_TRUE(scene->removeNamedJointState("", "home").has_value());
  EXPECT_FALSE(scene->getNamedJointState("", "home").has_value());
}

TEST_F(RoboPlanSceneTest, TestNamedJointStateErrors) {
  std::map<std::string, std::vector<double>> positions = {
      {"shoulder_pan_joint", {0.0}}, {"shoulder_lift_joint", {0.0}}, {"elbow_joint", {0.0}},
      {"wrist_1_joint", {0.0}},      {"wrist_2_joint", {0.0}},       {"wrist_3_joint", {0.0}}};
  EXPECT_FALSE(scene->addNamedJointState("no_such_group", "home", positions).has_value());

  auto missing = positions;
  missing.erase("elbow_joint");
  EXPECT_FALSE(scene->addNamedJointState("arm", "home", missing).has_value());

  auto extra = positions;
  extra["not_a_joint"] = {0.0};
  EXPECT_FALSE(scene->addNamedJointState("arm", "home", extra).has_value());

  positions["elbow_joint"] = {100.0};
  EXPECT_FALSE(scene->addNamedJointState("arm", "home", positions).has_value());

  EXPECT_TRUE(scene->getNamedJointStateNames().empty());
}

TEST(RoboPlanSceneKinovaTest, TestNamedJointStatesFromSrdf) {
  const auto model_prefix = example_models::get_package_models_dir();
  const std::vector<std::filesystem::path> package_paths = {
      example_models::get_package_share_dir()};
  Scene scene("test_scene",
              loadUrdfSceneDescription(model_prefix / "kinova_robot_model" / "kinova_robotiq.urdf",
                                       package_paths));
  const auto imported =
      scene.importSrdf(loadTextFile(model_prefix / "kinova_robot_model" / "kinova_robotiq.srdf"));
  ASSERT_TRUE(imported.has_value()) << imported.error();

  auto names = scene.getNamedJointStateNames();
  EXPECT_THAT(names["gripper"], ContainerEq(std::vector<std::string>{"Close", "Open"}));
  EXPECT_THAT(names["manipulator"],
              ContainerEq(std::vector<std::string>{"Home", "Retract", "Vertical"}));

  // The manipulator's continuous joints are stored expanded to [cos, sin], in the group's
  // Pinocchio layout...
  const auto home = scene.getNamedJointState("manipulator", "Home");
  ASSERT_TRUE(home.has_value()) << home.error();
  Eigen::VectorXd q_collapsed(7);
  q_collapsed << 0.0, 0.26, 3.14, -2.27, 0.0, 0.96, 1.57;
  const auto q_expanded = expandContinuousJointPositions(scene, "manipulator", q_collapsed);
  ASSERT_TRUE(q_expanded.has_value()) << q_expanded.error();
  EXPECT_EQ(home->positions.size(), scene.getJointGroupInfo("manipulator")->q_indices.size());
  EXPECT_TRUE(home->positions.isApprox(*q_expanded, kTolerance));

  // ... and copied as-is into the full positions, with non-group joints from q_reference.
  const Eigen::VectorXd q_reference = scene.randomPositions();
  const auto maybe_q = scene.getNamedJointStatePositions("manipulator", "Home", q_reference);
  ASSERT_TRUE(maybe_q.has_value()) << maybe_q.error();
  const auto collapsed = collapseContinuousJointPositions(
      scene, "manipulator", (*maybe_q)(scene.getJointGroupInfo("manipulator")->q_indices));
  ASSERT_TRUE(collapsed.has_value()) << collapsed.error();
  EXPECT_TRUE(collapsed->isApprox(q_collapsed, kTolerance));

  // The gripper's mimic joints follow the mimicked joint.
  const auto close = scene.getNamedJointStatePositions("gripper", "Close", q_reference);
  ASSERT_TRUE(close.has_value()) << close.error();
  const auto& knuckle_q_idx =
      scene.getModel().idx_qs[scene.getModel().getJointId("robotiq_85_left_knuckle_joint")];
  EXPECT_NEAR((*close)(knuckle_q_idx), 0.8, kTolerance);
}

TEST(RoboPlanScenePlanarTest, TestNamedJointStatesPlanar) {
  const std::string urdf = R"(
<robot name="robot">
  <link name="base_link"/>
  <link name="mobile_link"/>
  <link name="lift_link"/>
  <joint name="planar_base_joint" type="planar">
    <parent link="base_link"/>
    <child link="mobile_link"/>
    <axis xyz="0 0 1"/>
  </joint>
  <joint name="lift_joint" type="prismatic">
    <parent link="mobile_link"/>
    <child link="lift_link"/>
    <axis xyz="0 0 1"/>
    <limit lower="0.0" upper="1.0" effort="100" velocity="1.0"/>
  </joint>
</robot>
)";
  const std::string srdf = R"(
<robot name="robot">
  <group name="base_and_lift">
    <joint name="planar_base_joint"/>
    <joint name="lift_joint"/>
  </group>
  <group_state name="charge_pose" group="base_and_lift">
    <joint name="planar_base_joint" value="0.0 0.0 0.0" />
    <joint name="lift_joint" value="0.0" />
  </group_state>
</robot>
)";
  Scene scene("planar_scene", loadUrdfSceneDescriptionFromXml(urdf));
  const auto imported = scene.importSrdf(srdf);
  ASSERT_TRUE(imported.has_value()) << imported.error();
  EXPECT_THAT(scene.getNamedJointStateNames()["base_and_lift"],
              ContainerEq(std::vector<std::string>{"charge_pose"}));

  // Planar joints are stored as [x, y, cos(theta), sin(theta)].
  const auto charge_pose = scene.getNamedJointStatePositions("base_and_lift", "charge_pose");
  ASSERT_TRUE(charge_pose.has_value()) << charge_pose.error();
  Eigen::VectorXd q_expected(5);
  q_expected << 0.0, 0.0, 1.0, 0.0, 0.0;
  EXPECT_TRUE(charge_pose->isApprox(q_expected, kTolerance));

  std::map<std::string, std::vector<double>> positions = {
      {"planar_base_joint", {1.0, -2.0, std::numbers::pi / 2}}, {"lift_joint", {0.5}}};
  const auto added = scene.addNamedJointState("base_and_lift", "dock", positions);
  ASSERT_TRUE(added.has_value()) << added.error();
  const auto dock = scene.getNamedJointStatePositions("base_and_lift", "dock");
  ASSERT_TRUE(dock.has_value()) << dock.error();
  q_expected << 1.0, -2.0, 0.0, 1.0, 0.5;
  EXPECT_TRUE(dock->isApprox(q_expected, kTolerance));

  // Each joint must be given one value per velocity DOF.
  positions["planar_base_joint"] = {1.0};
  EXPECT_FALSE(scene.addNamedJointState("base_and_lift", "bad", positions).has_value());
  positions["planar_base_joint"] = {1.0, -2.0, 0.0};
  positions["lift_joint"] = {0.5, 0.5};
  EXPECT_FALSE(scene.addNamedJointState("base_and_lift", "bad", positions).has_value());
}

// so101's "arm" group (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll) is a
// strict subset of the full model, which also has a "gripper" joint outside the group — needed to
// exercise toFullJointVelocities' non-group-DOF-is-zero behavior.
class RoboPlanSceneSo101Test : public ::testing::Test {
protected:
  void SetUp() override {
    const auto model_prefix = example_models::get_package_models_dir();
    const std::vector<std::filesystem::path> package_paths = {
        example_models::get_package_share_dir()};
    const auto description =
        loadUrdfSceneDescription(model_prefix / "so101_robot_model" / "so101.urdf", package_paths);
    scene = std::make_unique<Scene>("test_scene", description);
    if (const auto imported =
            scene->importSrdf(loadTextFile(model_prefix / "so101_robot_model" / "so101.srdf"));
        !imported) {
      throw std::runtime_error(imported.error());
    }
  }

public:
  std::unique_ptr<Scene> scene;
};

TEST_F(RoboPlanSceneSo101Test, ToFullJointVelocitiesPlacesGroupZerosRest) {
  ASSERT_EQ(scene->getModel().nv, 6);

  const auto maybe_group_info = scene->getJointGroupInfo("arm");
  ASSERT_TRUE(maybe_group_info.has_value()) << maybe_group_info.error();
  const auto& v_indices = maybe_group_info.value().v_indices;
  ASSERT_EQ(v_indices.size(), 5);  // "arm" excludes the "gripper" joint's DOF.

  Eigen::VectorXd v_reduced(5);
  v_reduced << 1.0, 2.0, 3.0, 4.0, 5.0;
  const Eigen::VectorXd v_full = scene->toFullJointVelocities("arm", v_reduced);

  ASSERT_EQ(v_full.size(), 6);
  EXPECT_TRUE(v_full(v_indices).isApprox(v_reduced, kTolerance));
}

TEST_F(RoboPlanSceneSo101Test, ToFullJointVelocitiesWrongSizeThrows) {
  const Eigen::VectorXd v_wrong_size = Eigen::VectorXd::Zero(3);
  EXPECT_THROW(scene->toFullJointVelocities("arm", v_wrong_size), std::runtime_error);
}

TEST_F(RoboPlanSceneSo101Test, ToFullJointVelocitiesUnknownGroupThrows) {
  const Eigen::VectorXd v = Eigen::VectorXd::Zero(5);
  EXPECT_THROW(scene->toFullJointVelocities("no_such_group", v), std::runtime_error);
}

}  // namespace roboplan
