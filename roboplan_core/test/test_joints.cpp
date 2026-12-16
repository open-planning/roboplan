#include <gmock/gmock.h>
#include <gtest/gtest.h>
#include <memory>
#include <vector>

#include <roboplan/core/path_utils.hpp>
#include <roboplan/core/scene.hpp>
#include <roboplan/core/scene_utils.hpp>

// TODO: The next Pinocchio release should support mimics of continuous joints.
// https://github.com/stack-of-tasks/pinocchio/pull/2756/files
const std::string kUrdf = R"(
<robot name="robot">
  <link name="base_link"/>
  <link name="link1" />
  <link name="link2" />
  <link name="link3" />
  <joint name="continuous_joint" type="continuous">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>
  <joint name="revolute_joint" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
  <joint name="mimic_joint" type="revolute">
    <parent link="link2"/>
    <child link="link3"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
    <mimic joint="revolute_joint" multiplier="1.0" offset="0.0"/>
  </joint>
</robot>
)";

const std::string kSrdf = R"(
<robot name="robot">
  <group name="arm">
    <joint name="revolute_joint"/>
    <joint name="mimic_joint"/>
  </group>
  <disable_collisions link1="base_link" link2="link1" reason="Adjacent"/>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
  <disable_collisions link1="link2" link2="link3" reason="Adjacent"/>
</robot>
)";

namespace roboplan {

class RoboPlanJointTest : public ::testing::Test {
protected:
  void SetUp() override {
    scene = std::make_unique<Scene>("test_scene", loadUrdfSceneDescriptionFromXml(kUrdf));
    const auto imported = scene->importSrdf(kSrdf);
    ASSERT_TRUE(imported.has_value()) << imported.error();
  }

public:
  // No default constructor, so must be a pointer.
  std::unique_ptr<Scene> scene;
};

TEST_F(RoboPlanJointTest, SceneProperties) {
  // Verify actuated and full joint name lists
  ASSERT_EQ(scene->getJointNames(),
            (std::vector<std::string>{"continuous_joint", "revolute_joint"}));
  const std::vector<std::string> expected_joint_names_with_mimics = {
      "continuous_joint", "revolute_joint", "mimic_joint"};
  ASSERT_EQ(scene->getJointNamesWithMimics(), expected_joint_names_with_mimics);

  // Verify mimic joint info is as expected
  const auto mimic_joint_info = scene->getJointInfo("mimic_joint").value();
  ASSERT_EQ(mimic_joint_info.mimic_info.value().mimicked_joint_name, "revolute_joint");
  EXPECT_FLOAT_EQ(mimic_joint_info.mimic_info.value().scaling, 1.0);
  EXPECT_FLOAT_EQ(mimic_joint_info.mimic_info.value().offset, 0.0);

  // Verify joint group info is as expected for both the default and sub group.
  const auto full_group_info = scene->getJointGroupInfo("").value();
  ASSERT_EQ(full_group_info.joint_names, expected_joint_names_with_mimics);
  ASSERT_EQ(full_group_info.q_indices.size(), 3);  // Mimic joints have nq=0 in Pinocchio
  ASSERT_EQ(full_group_info.v_indices.size(), 2);
  ASSERT_EQ(full_group_info.nq_collapsed, 2);
  ASSERT_TRUE(full_group_info.has_continuous_dofs);
  // The default group should contain every link in the model.
  EXPECT_THAT(full_group_info.link_names,
              ::testing::UnorderedElementsAre("base_link", "link1", "link2", "link3"));

  const auto arm_group_info = scene->getJointGroupInfo("arm").value();
  const std::vector<std::string> expected_arm_joint_names = {"revolute_joint", "mimic_joint"};
  ASSERT_EQ(arm_group_info.joint_names, expected_arm_joint_names);
  ASSERT_EQ(arm_group_info.q_indices.size(), 1);  // Only revolute_joint has a q slot
  ASSERT_EQ(arm_group_info.v_indices.size(), 1);
  ASSERT_EQ(arm_group_info.nq_collapsed, 1);
  ASSERT_FALSE(arm_group_info.has_continuous_dofs);
  // The arm group lists revolute_joint and mimic_joint, whose child links are link2 and link3.
  EXPECT_THAT(arm_group_info.link_names, ::testing::UnorderedElementsAre("link2", "link3"));
}

TEST_F(RoboPlanJointTest, JointIndices) {
  // The continuous joint has two position entries (cos, sin) but one velocity entry, so the
  // revolute joint's position and velocity indices differ.
  EXPECT_THAT(scene->getJointPositionIndices({"continuous_joint", "revolute_joint"}),
              ::testing::ElementsAre(0, 1, 2));
  EXPECT_THAT(scene->getJointVelocityIndices({"continuous_joint", "revolute_joint"}),
              ::testing::ElementsAre(0, 1));
  EXPECT_THAT(scene->getJointVelocityIndices({"revolute_joint"}), ::testing::ElementsAre(1));

  EXPECT_THROW(scene->getJointPositionIndices({"no_such_joint"}), std::invalid_argument);
  EXPECT_THROW(scene->getJointVelocityIndices({"no_such_joint"}), std::invalid_argument);
}

TEST_F(RoboPlanJointTest, JointGroupLinksFromChainAndExplicitLinks) {
  // A chain group should pull in every link along the chain, and an explicit <link> element
  // should be added on top of the links derived from the group's joints.
  const std::string srdf = R"(
<robot name="robot">
  <group name="chain_group">
    <chain base_link="base_link" tip_link="link3"/>
  </group>
  <group name="explicit_group">
    <joint name="revolute_joint"/>
    <link name="base_link"/>
  </group>
  <group name="nested">
    <group name="chain_group"/>
  </group>
</robot>
)";
  Scene scene("chain_scene", loadUrdfSceneDescriptionFromXml(kUrdf));
  const auto imported = scene.importSrdf(srdf);
  ASSERT_TRUE(imported.has_value()) << imported.error();

  // The chain from base_link to link3 covers link1, link2, and link3 (base_link is excluded).
  const auto chain_info = scene.getJointGroupInfo("chain_group").value();
  EXPECT_THAT(chain_info.link_names, ::testing::UnorderedElementsAre("link1", "link2", "link3"));

  // The explicit group derives link2 from revolute_joint and additionally includes base_link.
  const auto explicit_info = scene.getJointGroupInfo("explicit_group").value();
  EXPECT_THAT(explicit_info.link_names, ::testing::UnorderedElementsAre("base_link", "link2"));

  const auto nested_info = scene.getJointGroupInfo("nested").value();
  EXPECT_THAT(nested_info.joint_names, ::testing::ElementsAreArray(chain_info.joint_names));
}

TEST(RoboPlanJointGroupTest, SceneWithoutSrdfExposesOnlyDefaultGroup) {
  // Omitting the SRDF should still build a scene with the default whole-model joint group, but
  // without any SRDF-defined groups.
  Scene scene("no_srdf_scene", loadUrdfSceneDescriptionFromXml(kUrdf));

  const auto default_info = scene.getJointGroupInfo("").value();
  EXPECT_THAT(default_info.joint_names,
              ::testing::ElementsAre("continuous_joint", "revolute_joint", "mimic_joint"));

  EXPECT_FALSE(scene.getJointGroupInfo("arm").has_value());
}

TEST(RoboPlanJointGroupTest, AddGroupFromJointsChainAndGroups) {
  Scene scene("groups_scene", loadUrdfSceneDescriptionFromXml(kUrdf));

  const auto arm = scene.addGroup("arm", {"revolute_joint", "mimic_joint"});
  ASSERT_TRUE(arm.has_value()) << arm.error();
  const auto arm_info = scene.getJointGroupInfo("arm").value();
  EXPECT_THAT(arm_info.joint_names, ::testing::ElementsAre("revolute_joint", "mimic_joint"));
  EXPECT_THAT(arm_info.link_names, ::testing::UnorderedElementsAre("link2", "link3"));

  const auto chain = scene.addGroupFromChain("chain_group", "base_link", "link3");
  ASSERT_TRUE(chain.has_value()) << chain.error();
  const auto chain_info = scene.getJointGroupInfo("chain_group").value();
  EXPECT_THAT(chain_info.joint_names,
              ::testing::ElementsAre("continuous_joint", "revolute_joint", "mimic_joint"));
  EXPECT_THAT(chain_info.link_names, ::testing::UnorderedElementsAre("link1", "link2", "link3"));

  const auto combined = scene.addGroupFromGroups("arm_and_base", {"", "arm"});
  ASSERT_TRUE(combined.has_value()) << combined.error();
  const auto combined_info = scene.getJointGroupInfo("arm_and_base").value();
  EXPECT_THAT(combined_info.joint_names,
              ::testing::ElementsAre("continuous_joint", "revolute_joint", "mimic_joint",
                                     "revolute_joint", "mimic_joint"));

  EXPECT_FALSE(scene.addGroup("", {"revolute_joint"}).has_value());
  EXPECT_FALSE(scene.addGroup("bad", {"missing_joint"}).has_value());
  EXPECT_FALSE(scene.addGroupFromGroups("bad", {"missing_group"}).has_value());
}

TEST(RoboPlanJointGroupTest, RemoveGroup) {
  Scene scene("groups_scene", loadUrdfSceneDescriptionFromXml(kUrdf));

  ASSERT_TRUE(scene.addGroup("arm", {"revolute_joint", "mimic_joint"}).has_value());
  ASSERT_TRUE(scene.addGroupFromGroups("arm_copy", {"arm"}).has_value());

  // Removing the group works, and it can no longer be looked up
  const auto removed = scene.removeGroup("arm");
  ASSERT_TRUE(removed.has_value()) << removed.error();
  const auto lookup = scene.getJointGroupInfo("arm");
  ASSERT_FALSE(lookup.has_value());
  EXPECT_EQ(lookup.error(), "Group name 'arm' not found in joint_group_info_map_.");

  // A group built from the removed group is not affected.
  const auto copy_info = scene.getJointGroupInfo("arm_copy").value();
  EXPECT_THAT(copy_info.joint_names, ::testing::ElementsAre("revolute_joint", "mimic_joint"));

  // Removing a missing group is an error
  const auto missing = scene.removeGroup("arm");
  ASSERT_FALSE(missing.has_value());
  EXPECT_EQ(missing.error(), "Group name 'arm' not found in joint_group_info_map_.");

  // Removing the default group is an error, and the default group is kept
  const auto default_group = scene.removeGroup("");
  ASSERT_FALSE(default_group.has_value());
  EXPECT_EQ(default_group.error(), "Cannot remove the default whole-model group.");
  EXPECT_TRUE(scene.getJointGroupInfo("").has_value());
}

TEST_F(RoboPlanJointTest, CurrentJointPositionsWithMimics) {
  Eigen::VectorXd q(3);
  q << 1.0, 0.0, 0.5;
  scene->setJointPositions(q);

  const auto& q_current = scene->getCurrentJointPositions();
  ASSERT_EQ(q_current.size(), 3);
  EXPECT_FLOAT_EQ(q_current(0), 1.0);
  EXPECT_FLOAT_EQ(q_current(1), 0.0);
  EXPECT_FLOAT_EQ(q_current(2), 0.5);

  const auto positions_with_mimics = scene->getCurrentJointPositionsWithMimics();
  ASSERT_EQ(positions_with_mimics.size(), 4);
  EXPECT_FLOAT_EQ(positions_with_mimics(0), 1.0);
  EXPECT_FLOAT_EQ(positions_with_mimics(1), 0.0);
  EXPECT_FLOAT_EQ(positions_with_mimics(2), 0.5);
  EXPECT_FLOAT_EQ(positions_with_mimics(3), 0.5);
}

TEST_F(RoboPlanJointTest, VerifyMimics) {
  // Pinocchio mimic joints share the mimicked q segment; FK moves link3 when revolute changes.
  Eigen::VectorXd q(3);
  q << 1.0, 0.0, 0.5;
  const auto t_revolute = scene->forwardKinematics(q, "link3");
  q[2] = 1.0;
  const auto t_mimicked = scene->forwardKinematics(q, "link3");
  EXPECT_FALSE(t_revolute.isApprox(t_mimicked));
}

TEST_F(RoboPlanJointTest, RandomPositions) {
  // Reduced q: continuous [cos, sin] + revolute; mimic has no separate entry.
  const auto random_positions = scene->randomPositions();
  EXPECT_EQ(random_positions.size(), 3);
}

TEST_F(RoboPlanJointTest, ExpandCollapse) {
  Eigen::VectorXd pos(3);
  pos << 0.7071067, -0.7071067, 0.5;  // -45 degrees on continuous

  // Collapse the continuous joint
  Eigen::VectorXd expected_collapsed(2);
  expected_collapsed << -0.785398, 0.5;
  const auto maybe_collapsed = collapseContinuousJointPositions(*scene, "", pos);
  ASSERT_TRUE(maybe_collapsed.has_value()) << maybe_collapsed.error();
  const auto& collapsed = maybe_collapsed.value();
  ASSERT_EQ(collapsed.size(), 2);
  EXPECT_FLOAT_EQ(collapsed(0), expected_collapsed(0));
  EXPECT_FLOAT_EQ(collapsed(1), expected_collapsed(1));

  // Expand and ensure we get back the original pose
  const auto maybe_expanded = expandContinuousJointPositions(*scene, "", collapsed);
  ASSERT_TRUE(maybe_expanded.has_value()) << maybe_expanded.error();
  const auto& expanded = maybe_expanded.value();
  ASSERT_EQ(expanded.size(), 3);
  EXPECT_FLOAT_EQ(expanded(0), pos(0));
  EXPECT_FLOAT_EQ(expanded(1), pos(1));
  EXPECT_FLOAT_EQ(expanded(2), pos(2));
}

TEST(RoboPlanFloatingJointTest, ValidateFloatingBaseConfiguration) {
  const std::string urdf = R"(
<robot name="floating_robot">
  <link name="world"/>
  <link name="base_link"/>
  <link name="link1"/>
  <joint name="floating_joint" type="floating">
    <parent link="world"/>
    <child link="base_link"/>
  </joint>
  <joint name="revolute_joint" type="revolute">
    <parent link="base_link"/>
    <child link="link1"/>
    <axis xyz="0 0 1"/>
    <limit lower="-1.0" upper="1.0" effort="100" velocity="1.0"/>
  </joint>
</robot>
)";
  Scene scene("floating_scene", loadUrdfSceneDescriptionFromXml(urdf));
  ASSERT_EQ(scene.getJointInfo("floating_joint").value().type, JointType::FLOATING);
  ASSERT_EQ(scene.getModel().nq, 8);

  // [x, y, z, qx, qy, qz, qw, revolute]
  Eigen::VectorXd q{{1.0, -2.0, 0.5, 0.0, 0.0, 0.0, 1.0, 0.5}};
  EXPECT_TRUE(scene.isValidConfiguration(q));
  EXPECT_TRUE(scene.validateReferencePositions(q).has_value());

  // A non-unit quaternion is invalid.
  Eigen::VectorXd q_bad_quat = q;
  q_bad_quat(6) = 2.0;
  EXPECT_FALSE(scene.isValidConfiguration(q_bad_quat));
  EXPECT_FALSE(scene.validateReferencePositions(q_bad_quat).has_value());

  // Limits on the other joints are still enforced.
  Eigen::VectorXd q_bad_revolute = q;
  q_bad_revolute(7) = 2.0;
  EXPECT_FALSE(scene.isValidConfiguration(q_bad_revolute));
  EXPECT_FALSE(scene.validateReferencePositions(q_bad_revolute).has_value());

  // Clamping renormalizes the quaternion and clamps the rest.
  Eigen::VectorXd q_bad = q_bad_quat;
  q_bad(7) = 2.0;
  const auto q_clamped = scene.clampToValidConfiguration(q_bad);
  EXPECT_TRUE(scene.isValidConfiguration(q_clamped));
  EXPECT_TRUE(q_clamped.head<3>().isApprox(q.head<3>()));
  EXPECT_DOUBLE_EQ(q_clamped(7), 1.0);

  // Random positions are valid, and their rotations differ.
  scene.setRngSeed(1234);
  const auto q_random = scene.randomPositions();
  EXPECT_TRUE(scene.isValidConfiguration(q_random));
  EXPECT_FALSE(q_random.segment<4>(3).isApprox(scene.randomPositions().segment<4>(3)));

  // The quaternion collapses to a rotation vector and back.
  const auto info = scene.getJointGroupInfo("").value();
  EXPECT_TRUE(info.has_continuous_dofs);
  EXPECT_EQ(info.nq_collapsed, 7u);
  const auto collapsed = collapseContinuousJointPositions(scene, "", q_random);
  ASSERT_TRUE(collapsed.has_value()) << collapsed.error();
  ASSERT_EQ(collapsed->size(), 7);
  const auto expanded = expandContinuousJointPositions(scene, "", collapsed.value());
  ASSERT_TRUE(expanded.has_value()) << expanded.error();
  EXPECT_NEAR(scene.configurationDistance(q_random, expanded.value()), 0.0, 1.0e-9);
}

}  // namespace roboplan
