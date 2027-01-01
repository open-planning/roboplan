#include <atomic>
#include <cmath>
#include <gtest/gtest.h>
#include <iostream>
#include <limits>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <string>
#include <thread>
#include <tuple>
#include <vector>

#include <pinocchio/math/rpy.hpp>

#include <roboplan/core/path_utils.hpp>
#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_rrt/rrt.hpp>

namespace roboplan {

class RoboPlanRRTTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto model_prefix = example_models::get_package_models_dir();
    const auto urdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.urdf";
    const auto srdf_path = model_prefix / "ur_robot_model" / "ur5_gripper.srdf";
    const std::vector<std::filesystem::path> package_paths = {
        example_models::get_package_share_dir()};
    const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
    scene = std::make_shared<Scene>("test_scene", description);
    if (const auto imported = scene->importSrdf(loadTextFile(srdf_path)); !imported) {
      throw std::runtime_error(imported.error());
    }

    // Pin the scene RNG so the tests below draw the same start/goal pairs on every run. Tests that
    // need a specific problem override this with their own setRngSeed.
    scene->setRngSeed(1234);
  }

public:
  // No default constructors, so must be pointers.
  std::shared_ptr<Scene> scene;
};

TEST(KdTreeTest, CircularDimsWrap) {
  // One linear and one circular coordinate. The second point is 0.2 rad away from the query
  // across the +/-pi seam, which is closer than the first point only if the angle wraps.
  KdTree tree;
  tree.reset({false, true});
  tree.addPoint(Eigen::VectorXd{{0.0, 2.0}});
  tree.addPoint(Eigen::VectorXd{{0.0, -3.0}});
  const Eigen::VectorXd query{{0.0, 3.1}};
  EXPECT_EQ(tree.nearest(query), 1);
  EXPECT_EQ(tree.withinRadius(query, 0.5), std::vector<int>{1});
  EXPECT_EQ(tree.withinRadius(query, 2.0).size(), 2);
}

TEST(KdTreeTest, RejectsWrongDimension) {
  KdTree tree;
  tree.reset({false, true});
  const Eigen::VectorXd bad{{0.0, 0.0, 0.0}};
  EXPECT_THROW(tree.addPoint(bad), std::invalid_argument);
  EXPECT_THROW(tree.nearest(bad), std::invalid_argument);
  EXPECT_THROW(tree.withinRadius(bad, 1.0), std::invalid_argument);
}

TEST_F(RoboPlanRRTTest, Plan) {
  RRTOptions options;
  options.group_name = "arm";
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  const auto maybe_q_start = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q_start.has_value());
  const auto maybe_q_goal = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q_goal.has_value());

  JointConfiguration start;
  start.positions = maybe_q_start.value();
  JointConfiguration goal;
  goal.positions = maybe_q_goal.value();

  const auto maybe_path = rrt->plan(start, goal);
  ASSERT_TRUE(maybe_path.has_value());

  // Ensure the path starts and ends at the correct configurations.
  const auto path = maybe_path.value();
  std::cout << path << "\n";
  ASSERT_EQ(path.positions[0], start.positions);
  ASSERT_EQ(path.positions.back(), goal.positions);
}

TEST_F(RoboPlanRRTTest, PlanRRTConnect) {
  RRTOptions options;
  options.group_name = "arm";
  options.rrt_connect = true;
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  const auto maybe_q_start = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q_start.has_value());
  const auto maybe_q_goal = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q_goal.has_value());

  JointConfiguration start;
  start.positions = maybe_q_start.value();
  JointConfiguration goal;
  goal.positions = maybe_q_goal.value();

  const auto maybe_path = rrt->plan(start, goal);
  ASSERT_TRUE(maybe_path.has_value());

  // Ensure the path starts and ends at the correct configurations.
  const auto path = maybe_path.value();
  std::cout << path << "\n";
  ASSERT_EQ(path.positions[0], start.positions);
  ASSERT_EQ(path.positions.back(), goal.positions);
}

TEST_F(RoboPlanRRTTest, PlanRRTStar) {
  // Plan the same problem with and without RRT*. RRT* keeps rewiring until its budget runs out, so
  // its path must be equal or shorter than plain RRT.
  //
  // This seed fixes a non-trivial start/goal pair where plain RRT wanders noticeably, so rewiring
  // produces a clearly shorter path.
  scene->setRngSeed(4);
  JointConfiguration start, goal;
  start.positions = scene->randomCollisionFreePositions().value();
  goal.positions = scene->randomCollisionFreePositions().value();

  const auto plan_with = [&](bool rrt_star) {
    RRTOptions options;
    options.group_name = "arm";
    options.rrt_star = rrt_star;
    // Disable fast_return so RRT* optimizes, and bound the search by a fixed node budget (not a
    // wall-clock time budget). A node budget makes both runs do exactly the same amount of work
    // for the same seed, so the comparison is deterministic and independent of machine load.
    options.fast_return = false;
    options.max_nodes = 150;
    auto rrt = std::make_unique<RRT>(scene, options);
    rrt->setRngSeed(1234);
    return rrt->plan(start, goal);
  };

  const auto maybe_star_path = plan_with(/*rrt_star*/ true);
  const auto maybe_rrt_path = plan_with(/*rrt_star*/ false);
  ASSERT_TRUE(maybe_star_path.has_value());
  ASSERT_TRUE(maybe_rrt_path.has_value());

  // Ensure the path starts and ends at the correct configurations.
  const auto path = maybe_star_path.value();
  std::cout << path << "\n";
  ASSERT_EQ(path.positions[0], start.positions);
  ASSERT_EQ(path.positions.back(), goal.positions);

  // RRT* must never produce a longer path than plain RRT.
  const auto star_length = computePathLength(*scene, "arm", maybe_star_path.value()).value();
  const auto rrt_length = computePathLength(*scene, "arm", maybe_rrt_path.value()).value();
  EXPECT_LE(star_length, rrt_length);
}

TEST_F(RoboPlanRRTTest, PlanRRTStarConnect) {
  // RRT* rewiring with RRT-Connect tree growth, against plain RRT-Connect on the same seeded
  // problem (see PlanRRTStar). The rewired path must be equal or shorter.
  //
  // Plain RRT-Connect already produces fairly direct paths, so rewiring's benefit is smaller; this
  // seed still gives a clear gain.
  scene->setRngSeed(4);
  JointConfiguration start, goal;
  start.positions = scene->randomCollisionFreePositions().value();
  goal.positions = scene->randomCollisionFreePositions().value();

  const auto plan_with = [&](bool rrt_star) {
    RRTOptions options;
    options.group_name = "arm";
    options.rrt_connect = true;
    options.rrt_star = rrt_star;
    // Bound by a fixed node budget rather than wall-clock time, so the comparison is deterministic
    // and independent of machine load (see PlanRRTStar for the rationale).
    options.fast_return = false;
    options.max_nodes = 150;
    auto rrt = std::make_unique<RRT>(scene, options);
    rrt->setRngSeed(1234);
    return rrt->plan(start, goal);
  };

  const auto maybe_star_path = plan_with(/*rrt_star*/ true);
  const auto maybe_connect_path = plan_with(/*rrt_star*/ false);
  ASSERT_TRUE(maybe_star_path.has_value());
  ASSERT_TRUE(maybe_connect_path.has_value());

  // Ensure the path starts and ends at the correct configurations.
  const auto path = maybe_star_path.value();
  std::cout << path << "\n";
  ASSERT_EQ(path.positions[0], start.positions);
  ASSERT_EQ(path.positions.back(), goal.positions);

  // RRT*-Connect must never produce a longer path than plain RRT-Connect.
  const auto star_length = computePathLength(*scene, "arm", maybe_star_path.value()).value();
  const auto connect_length = computePathLength(*scene, "arm", maybe_connect_path.value()).value();
  EXPECT_LE(star_length, connect_length);
}

TEST_F(RoboPlanRRTTest, FastReturnUsesFullBudget) {
  // fast_return is independent of the planner mode: with plain RRT, disabling it should keep
  // planning past the first solution until the node budget is exhausted.
  // Draw the problem once: the two runs are only comparable if they plan between the same
  // endpoints, and drawing inside the lambda would advance the scene RNG between them.
  JointConfiguration start, goal;
  start.positions = scene->randomCollisionFreePositions().value();
  goal.positions = scene->randomCollisionFreePositions().value();

  const auto plan_and_count = [&](bool fast_return) {
    RRTOptions options;
    options.group_name = "arm";
    options.max_connection_distance = 0.5;
    options.max_nodes = 200;
    options.fast_return = fast_return;
    options.max_planning_time = 1.0;
    auto rrt = std::make_unique<RRT>(scene, options);
    rrt->setRngSeed(1234);

    const auto maybe_path = rrt->plan(start, goal);
    EXPECT_TRUE(maybe_path.has_value());
    const auto [start_nodes, goal_nodes] = rrt->getNodes();
    return start_nodes.size() + goal_nodes.size();
  };

  // Returning on the first path uses fewer nodes than running to the full budget.
  EXPECT_LT(plan_and_count(/*fast_return*/ true), plan_and_count(/*fast_return*/ false));
}

TEST_F(RoboPlanRRTTest, InvalidConfigurations) {
  RRTOptions options;
  options.group_name = "arm";
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  const auto valid_pose = scene->randomCollisionFreePositions().value();
  const Eigen::VectorXd invalid_pose{{-6, -6, -6, -6, -6, -6}};

  JointConfiguration start;
  start.positions = valid_pose;
  JointConfiguration goal;
  goal.positions = invalid_pose;

  // Planning will fail as the goal configuration is unreachable due to joint limits.
  const auto path = rrt->plan(start, goal);
  ASSERT_FALSE(path.has_value());
}

TEST_F(RoboPlanRRTTest, PlanMultipleGoals) {
  // Every planner variant must return a path that starts at the start and ends exactly at the
  // goal whose index it reports.
  JointConfiguration start;
  start.positions = scene->randomCollisionFreePositions().value();
  std::vector<JointConfiguration> goals(3);
  for (auto& goal : goals) {
    goal.positions = scene->randomCollisionFreePositions().value();
  }

  struct Variant {
    const char* name;
    bool rrt_connect;
    bool rrt_star;
  };
  for (const auto& variant : {Variant{"RRT", false, false}, Variant{"RRT-Connect", true, false},
                              Variant{"RRT*", false, true}, Variant{"RRT*-Connect", true, true}}) {
    SCOPED_TRACE(variant.name);
    RRTOptions options;
    options.group_name = "arm";
    options.max_connection_distance = 1.0;
    options.rrt_connect = variant.rrt_connect;
    options.rrt_star = variant.rrt_star;
    // RRT* only rewires when it runs to budget, so give it a fixed node budget to exhaust.
    if (variant.rrt_star) {
      options.fast_return = false;
      options.max_nodes = 300;
    }
    auto rrt = std::make_unique<RRT>(scene, options);
    rrt->setRngSeed(1234);

    const auto maybe_result = rrt->planToAny(start, goals);
    ASSERT_TRUE(maybe_result.has_value()) << maybe_result.error();
    const auto& [path, goal_index] = maybe_result.value();
    ASSERT_EQ(path.positions[0], start.positions);
    ASSERT_LT(goal_index, goals.size());
    ASSERT_EQ(path.positions.back(), goals[goal_index].positions);

    // Every goal is a root of the goal tree.
    const auto [start_nodes, goal_nodes] = rrt->getNodes();
    ASSERT_GE(goal_nodes.size(), goals.size());
    for (size_t i = 0; i < goals.size(); ++i) {
      EXPECT_EQ(goal_nodes[i].parent_id, -1);
    }
  }
}

TEST_F(RoboPlanRRTTest, PlanMultipleGoalsConsidersEveryGoalForDirectConnection) {
  // Only the second goal is close enough to connect straight from the start, so the planner must
  // look past the first goal and return the direct two-waypoint path to the second.
  RRTOptions options;
  options.group_name = "arm";
  options.max_connection_distance = 0.5;
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  JointConfiguration start, far_goal, near_goal;
  start.positions = scene->randomCollisionFreePositions().value();
  far_goal.positions = scene->randomCollisionFreePositions().value();
  near_goal.positions = start.positions;
  near_goal.positions(0) += 0.05;
  ASSERT_GT(scene->configurationDistance(start.positions, far_goal.positions),
            options.max_connection_distance);
  ASSERT_FALSE(scene->hasCollisions(near_goal.positions));

  JointConfiguration goals[] = {far_goal, near_goal};
  const auto maybe_result = rrt->planToAny(start, goals);
  ASSERT_TRUE(maybe_result.has_value()) << maybe_result.error();
  const auto& [path, goal_index] = maybe_result.value();
  ASSERT_EQ(path.positions.size(), 2);
  ASSERT_EQ(path.positions[0], start.positions);
  ASSERT_EQ(path.positions[1], near_goal.positions);
  ASSERT_EQ(goal_index, 1);
}

TEST_F(RoboPlanRRTTest, PlanMultipleGoalsDirectConnectionPrefersClosest) {
  // Both goals connect straight from the start. The farther one is listed first, so the planner
  // must pick the closer one regardless of fast_return.
  JointConfiguration start, farther_goal, closer_goal;
  start.positions = scene->randomCollisionFreePositions().value();
  farther_goal.positions = start.positions;
  farther_goal.positions(0) += 0.2;
  closer_goal.positions = start.positions;
  closer_goal.positions(0) -= 0.05;
  ASSERT_FALSE(scene->hasCollisions(farther_goal.positions));
  ASSERT_FALSE(scene->hasCollisions(closer_goal.positions));

  for (const bool fast_return : {true, false}) {
    SCOPED_TRACE("fast_return = " + std::to_string(fast_return));
    RRTOptions options;
    options.group_name = "arm";
    options.max_connection_distance = 0.5;
    options.fast_return = fast_return;
    auto rrt = std::make_unique<RRT>(scene, options);
    rrt->setRngSeed(1234);

    const auto result =
        rrt->planToAny(start, std::vector<JointConfiguration>{farther_goal, closer_goal});
    ASSERT_TRUE(result.has_value()) << result.error();
    ASSERT_EQ(result->path.positions.size(), 2);
    ASSERT_EQ(result->path.positions[1], closer_goal.positions);
    ASSERT_EQ(result->goal_index, 1);
  }
}

TEST_F(RoboPlanRRTTest, PlanMultipleGoalsRejectsBadGoals) {
  RRTOptions options;
  options.group_name = "arm";
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  JointConfiguration start, valid_goal, invalid_goal;
  start.positions = scene->randomCollisionFreePositions().value();
  valid_goal.positions = scene->randomCollisionFreePositions().value();
  invalid_goal.positions = Eigen::VectorXd{{-6, -6, -6, -6, -6, -6}};

  // An empty goal set has nothing to plan to.
  const auto empty_result = rrt->planToAny(start, std::vector<JointConfiguration>{});
  ASSERT_FALSE(empty_result.has_value());
  EXPECT_NE(empty_result.error().find("No goal configurations"), std::string::npos);

  // One bad goal fails the whole request, and the error names which goal it was.
  const auto invalid_result =
      rrt->planToAny(start, std::vector<JointConfiguration>{valid_goal, invalid_goal});
  ASSERT_FALSE(invalid_result.has_value());
  EXPECT_NE(invalid_result.error().find("goal configuration 1"), std::string::npos)
      << invalid_result.error();
}

TEST_F(RoboPlanRRTTest, PlanWithReferenceConfiguration) {
  // Plan for the wrist only; the rest of the arm comes from the reference configuration.
  ASSERT_TRUE(scene->addGroup("wrist", {"wrist_1_joint", "wrist_2_joint", "wrist_3_joint"}));

  // Place an obstacle on the forearm at q_blocked. Turning the shoulder half a turn clears it.
  const Eigen::VectorXd q_blocked{{1.5, -1.2, 1.5, -1.9, -1.57, 0.0}};
  Eigen::VectorXd q_clear = q_blocked;
  q_clear[0] -= std::numbers::pi;
  Eigen::Matrix4d obstacle_tform = Eigen::Matrix4d::Identity();
  obstacle_tform.topRightCorner<3, 1>() =
      scene->forwardKinematics(q_blocked, "forearm_link").topRightCorner<3, 1>();
  ASSERT_TRUE(scene->addBoxGeometry("obstacle", "universe", Box(0.15, 0.15, 0.15), obstacle_tform,
                                    Eigen::Vector4d(1.0, 0.0, 0.0, 1.0)));
  ASSERT_TRUE(scene->hasCollisions(q_blocked));
  ASSERT_FALSE(scene->hasCollisions(q_clear));

  JointConfiguration start, goal;
  start.positions = q_clear.tail<3>();
  goal.positions = Eigen::Vector3d(-1.0, -0.5, 1.0);

  RRTOptions options;
  options.group_name = "wrist";
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  // Without a reference, the scene's current positions put the forearm in the obstacle.
  scene->setJointPositions(q_blocked);
  const auto blocked = rrt->plan(start, goal);
  ASSERT_FALSE(blocked.has_value());
  EXPECT_NE(blocked.error().find("Start configuration is in collision"), std::string::npos);

  // With a clear reference, planning succeeds and the scene's positions are left untouched.
  const auto planned = rrt->plan(start, goal, {}, q_clear);
  ASSERT_TRUE(planned.has_value()) << planned.error();
  ASSERT_EQ(planned->positions.front(), start.positions);
  ASSERT_EQ(planned->positions.back(), goal.positions);
  EXPECT_EQ(scene->getCurrentJointPositions(), q_blocked);

  // A reference of the wrong size, or outside the joint limits, is rejected.
  EXPECT_FALSE(rrt->plan(start, goal, {}, Eigen::VectorXd::Zero(3)).has_value());
  Eigen::VectorXd q_out_of_limits = q_clear;
  q_out_of_limits[1] = 100.0;
  EXPECT_FALSE(rrt->plan(start, goal, {}, q_out_of_limits).has_value());

  // Shortcutting also uses the reference: a detour is only cut when checked against q_clear.
  JointPath detour_path;
  detour_path.joint_names = {"wrist_1_joint", "wrist_2_joint", "wrist_3_joint"};
  detour_path.positions = {start.positions, 0.5 * (start.positions + goal.positions),
                           goal.positions};
  detour_path.positions[1][0] += 1.0;

  PathShortcuttingOptions shortcut_options;
  shortcut_options.group_name = "wrist";
  shortcut_options.seed = 1234;
  PathShortcutter shortcutter(scene, shortcut_options);

  EXPECT_EQ(shortcutter.shortcut(detour_path).value().positions.size(), 3u);
  EXPECT_EQ(shortcutter.shortcut(detour_path, {}, q_clear).value().positions.size(), 2u);
  EXPECT_FALSE(shortcutter.shortcut(detour_path, {}, Eigen::VectorXd::Zero(3)).has_value());
  EXPECT_FALSE(shortcutter.shortcut(detour_path, {}, q_out_of_limits).has_value());
}

TEST_F(RoboPlanRRTTest, PlanningTimeout) {
  // Set planning timeout to be impossibly short.
  RRTOptions options;
  options.group_name = "arm";
  options.max_planning_time = 1E-6;
  options.max_connection_distance = 0.1;
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  const auto maybe_q_start = scene->randomCollisionFreePositions();
  const auto maybe_q_goal = scene->randomCollisionFreePositions();

  JointConfiguration start;
  start.positions = maybe_q_start.value();
  JointConfiguration goal;
  goal.positions = maybe_q_goal.value();

  // Planning will timeout.
  const auto path = rrt->plan(start, goal);
  ASSERT_FALSE(path.has_value());
}

TEST_F(RoboPlanRRTTest, TestGrowTree) {
  RRTOptions options;
  options.group_name = "arm";
  options.rrt_connect = false;
  options.max_connection_distance = 0.1;
  auto rrt = std::make_unique<RRT>(scene, options);

  const Eigen::VectorXd q_start{{0, 0, 0, 0, 0, 0}};
  const Eigen::VectorXd q_extend_expected{{0.1, 0, 0, 0, 0, 0}};
  const Eigen::VectorXd q_end{{0.5, 0, 0, 0, 0, 0}};

  const SceneContext scene_context(*scene);

  // Initialize the search to the start configuration.
  KdTree tree;
  std::vector<Node> nodes;
  rrt->initializeTree(tree, nodes, std::span<const Eigen::VectorXd>(&q_start, 1));

  // A single EXTEND step adds exactly one node at the expected configuration,
  // which is exactly options.max_connection_distance away.
  ASSERT_TRUE(rrt->growTree(tree, nodes, q_end, scene_context, /*greedy*/ false));
  ASSERT_EQ(nodes.size(), 2);
  ASSERT_EQ(nodes.back().config, q_extend_expected);

  // Reset the search tree and enable RRT-Connect.
  options.rrt_connect = true;
  auto rrt_connect = std::make_unique<RRT>(scene, options);
  rrt_connect->initializeTree(tree, nodes, std::span<const Eigen::VectorXd>(&q_start, 1));

  // A greedy CONNECT step will add exactly 6 nodes and reach q_end.
  ASSERT_TRUE(rrt_connect->growTree(tree, nodes, q_end, scene_context, /*greedy*/ true));
  ASSERT_EQ(nodes.size(), 6);
  ASSERT_EQ(nodes.back().config, q_end);
}

TEST_F(RoboPlanRRTTest, TestGrowTreeWithMultipleRoots) {
  RRTOptions options;
  options.group_name = "arm";
  options.max_connection_distance = 0.1;
  auto rrt = std::make_unique<RRT>(scene, options);

  const Eigen::VectorXd q_root_a{{0, 0, 0, 0, 0, 0}};
  const Eigen::VectorXd q_root_b{{0.4, 0, 0, 0, 0, 0}};
  const Eigen::VectorXd q_target{{0.5, 0, 0, 0, 0, 0}};

  const SceneContext scene_context(*scene);

  // Each configuration becomes its own root, indexed in the order given.
  KdTree tree;
  std::vector<Node> nodes;
  rrt->initializeTree(tree, nodes, std::vector<Eigen::VectorXd>{q_root_a, q_root_b});
  ASSERT_EQ(nodes.size(), 2);
  EXPECT_EQ(nodes[0].config, q_root_a);
  EXPECT_EQ(nodes[0].parent_id, -1);
  EXPECT_EQ(nodes[1].config, q_root_b);
  EXPECT_EQ(nodes[1].parent_id, -1);

  // Growing extends from whichever root is nearest the target, here the second one.
  ASSERT_TRUE(rrt->growTree(tree, nodes, q_target, scene_context, /*greedy*/ false));
  ASSERT_EQ(nodes.size(), 3);
  EXPECT_EQ(nodes.back().config, q_target);
  EXPECT_EQ(nodes.back().parent_id, 1);

  // The path back from the new node ends at the root it grew from.
  const auto path = rrt->getPath(nodes, nodes.back());
  ASSERT_EQ(path.positions.size(), 2);
  EXPECT_EQ(path.positions.back(), q_root_b);
}

TEST_F(RoboPlanRRTTest, TestJoinTrees) {
  RRTOptions options;
  options.group_name = "arm";
  options.rrt_connect = false;
  options.max_connection_distance = 0.1;
  auto rrt = std::make_unique<RRT>(scene, options);

  // Tree1 Nodes
  const Eigen::VectorXd q_start{{0, 0, 0, 0, 0, 0}};
  const Eigen::VectorXd q_start_nearest{{0.1, 0, 0, 0, 0, 0}};

  // Tree2 Nodes
  const Eigen::VectorXd q_goal_nearest{{0.2, 0, 0, 0, 0, 0}};
  const Eigen::VectorXd q_goal{{0.3, 0, 0, 0, 0, 0}};

  const std::vector<Eigen::VectorXd> expected_positions = {q_start, q_start_nearest, q_goal_nearest,
                                                           q_goal};

  const SceneContext scene_context(*scene);

  // Initialize the search to the start configuration.
  KdTree start_tree, goal_tree;
  std::vector<Node> start_nodes, goal_nodes;
  rrt->initializeTree(start_tree, start_nodes, std::span<const Eigen::VectorXd>(&q_start, 1));
  rrt->initializeTree(goal_tree, goal_nodes, std::span<const Eigen::VectorXd>(&q_goal, 1));

  // The nodes should both be appended directly to the start and goal nodes.
  ASSERT_TRUE(
      rrt->growTree(start_tree, start_nodes, q_start_nearest, scene_context, /*greedy*/ false));
  ASSERT_EQ(start_nodes.size(), 2);
  ASSERT_EQ(start_nodes.back().config, q_start_nearest);

  ASSERT_TRUE(
      rrt->growTree(goal_tree, goal_nodes, q_goal_nearest, scene_context, /*greedy*/ false));
  ASSERT_EQ(goal_nodes.size(), 2);
  ASSERT_EQ(goal_nodes.back().config, q_goal_nearest);

  // Starting from the start_tree, the trees should be joinable.
  const auto maybe_path = rrt->joinTrees(start_nodes, goal_tree, goal_nodes, true, scene_context);
  ASSERT_TRUE(maybe_path.has_value());
  ASSERT_EQ(maybe_path.value().first.positions, expected_positions);

  // Starting from the goal_tree, the trees should be joinable.
  const auto maybe_path2 =
      rrt->joinTrees(goal_nodes, start_tree, start_nodes, false, scene_context);
  ASSERT_TRUE(maybe_path2.has_value());
  ASSERT_EQ(maybe_path2.value().first.positions, expected_positions);
}

TEST_F(RoboPlanRRTTest, ConcurrentSeededPlansMatchTheSerialPlan) {
  // The determinism check that a data-race detector alone cannot make: several planners running at
  // once against one shared Scene must each produce exactly the path they produce running alone.
  constexpr unsigned int kSeed = 1234;
  constexpr int kNumThreads = 8;

  scene->setRngSeed(4);
  JointConfiguration start, goal;
  start.positions = scene->randomCollisionFreePositions().value();
  goal.positions = scene->randomCollisionFreePositions().value();

  RRTOptions options;
  options.group_name = "arm";
  options.rrt_connect = true;
  options.max_connection_distance = 0.5;
  options.max_nodes = 2000;

  const auto plan_once = [&]() {
    RRT rrt(scene, options);
    rrt.setRngSeed(kSeed);
    return rrt.plan(start, goal);
  };

  const auto serial_result = plan_once();
  ASSERT_TRUE(serial_result.has_value());
  const auto& expected = serial_result.value().positions;

  std::atomic<int> mismatches{0};
  std::vector<std::thread> workers;
  workers.reserve(kNumThreads);
  for (int t = 0; t < kNumThreads; ++t) {
    workers.emplace_back([&]() {
      const auto result = plan_once();
      if (!result.has_value() || result.value().positions.size() != expected.size()) {
        ++mismatches;
        return;
      }
      for (size_t i = 0; i < expected.size(); ++i) {
        if (!result.value().positions.at(i).isApprox(expected.at(i), 1.0e-12)) {
          ++mismatches;
        }
      }
    });
  }
  for (auto& worker : workers) {
    worker.join();
  }

  EXPECT_EQ(mismatches.load(), 0);
}

TEST(RoboPlanFloatingRRTTest, PlanWithFloatingBase) {
  const auto model_prefix = example_models::get_package_models_dir();
  // Make the joint between the arm and the world a floating one.
  auto urdf = loadTextFile(model_prefix / "ur_robot_model" / "ur5_gripper.urdf");
  const std::string fixed_joint = R"(<joint name="world_joint" type="fixed">)";
  urdf.replace(urdf.find(fixed_joint), fixed_joint.size(),
               R"(<joint name="world_joint" type="floating">)");
  auto scene = std::make_shared<Scene>(
      "floating_scene",
      loadUrdfSceneDescriptionFromXml(urdf, {example_models::get_package_share_dir()}));
  ASSERT_TRUE(scene->importSrdf(loadTextFile(model_prefix / "ur_robot_model" / "ur5_gripper.srdf"))
                  .has_value());
  ASSERT_TRUE(scene
                  ->addBoxGeometry("wall", "universe", Box(0.3, 2.0, 2.0),
                                   Eigen::Matrix4d::Identity(), Eigen::Vector4d::Ones())
                  .has_value());
  scene->setRngSeed(1234);

  // Start and end on opposite sides of the wall, each with a random base rotation. The base
  // position is sampled within 2 m of the origin, which leaves room to go around the wall.
  JointConfiguration start, goal;
  start.positions = scene->randomCollisionFreePositions().value();
  start.positions.head<3>() << -1.5, 0.0, 0.0;
  goal.positions = scene->randomCollisionFreePositions().value();
  goal.positions.head<3>() << 1.5, 0.0, 0.0;
  ASSERT_FALSE(scene->hasCollisions(start.positions));
  ASSERT_FALSE(scene->hasCollisions(goal.positions));
  ASSERT_TRUE(hasCollisionsAlongPath(*scene, start.positions, goal.positions, 0.01));

  RRTOptions options;
  options.rrt_connect = true;
  options.max_nodes = 10000;
  options.max_connection_distance = 1.0;
  options.collision_check_step_size = 0.02;
  RRT rrt(scene, options);
  rrt.setRngSeed(1234);
  const auto path = rrt.plan(start, goal);
  ASSERT_TRUE(path.has_value()) << path.error();
  EXPECT_GT(path->positions.size(), 2u);
  for (size_t i = 0; i + 1 < path->positions.size(); ++i) {
    EXPECT_TRUE(scene->isValidConfiguration(path->positions.at(i)));
    EXPECT_FALSE(hasCollisionsAlongPath(*scene, path->positions.at(i), path->positions.at(i + 1),
                                        options.collision_check_step_size));
  }
}

/// @brief Fixture for the pose constraint and constrained planning tests.
/// @details Constrains the UR5 tool frame to hold its z axis near vertical, leaving position and
/// the rotation about that axis free. The nominal orientation is a half turn about x, so a zero
/// displacement points the tool straight down.
class RoboPlanConstrainedRRTTest : public RoboPlanRRTTest {
protected:
  void SetUp() override {
    RoboPlanRRTTest::SetUp();

    Eigen::Matrix4d tform = Eigen::Matrix4d::Identity();
    tform.topLeftCorner<3, 3>() = pinocchio::rpy::rpyToMatrix(std::numbers::pi, 0.0, 0.0);

    const double tilt = 0.1;
    const double inf = std::numeric_limits<double>::infinity();
    TaskSpaceVector lower, upper;
    lower << -inf, -inf, -inf, -tilt, -tilt, -std::numbers::pi;
    upper << inf, inf, inf, tilt, tilt, std::numbers::pi;

    constraint = std::make_shared<PoseConstraint>(scene, "arm", "tool0", lower, upper, tform);
    constraints = {constraint};
    projector = std::make_unique<ConstraintProjector>(scene, "arm", constraints);
    q_indices = scene->getJointGroupInfo("arm").value().q_indices;

    // Projection is a local operation and does not converge from every configuration sampled
    // uniformly at random, since those can start arbitrarily far from the constraint. Pin the
    // scene RNG to a seed whose first two draws both project, so every test below starts from the
    // same reproducible pair rather than from whatever the draw happens to give.
    scene->setRngSeed(kSeed);
  }

public:
  /// @brief Scene RNG seed whose first two collision-free draws both project onto the constraint
  /// and are connectable under it.
  /// @details Connectability is the scarce part. This arm has six joints and the constraint pins
  /// two rotational degrees of freedom, so the set it leaves behind is thin and splits into
  /// components that a constrained path cannot cross -- reaching one from another would mean
  /// tipping the tool over. Most random pairs land in different components and are genuinely
  /// unreachable from one another, so the seed is pinned to a pair that is not.
  static constexpr unsigned int kSeed = 13;

public:
  std::shared_ptr<PoseConstraint> constraint;
  std::vector<std::shared_ptr<Constraint>> constraints;
  std::unique_ptr<ConstraintProjector> projector;
  Eigen::VectorXi q_indices;
};

TEST_F(RoboPlanConstrainedRRTTest, DisplacementMatchesForwardKinematics) {
  const auto maybe_q = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q.has_value());
  const auto& q = maybe_q.value();

  // The displacement is the tool pose expressed in the region frame, so recomposing it against the
  // region transform must reproduce plain forward kinematics.
  const auto displacement = constraint->computeDisplacement(q);
  const pinocchio::SE3 region(constraint->getTransform());
  const pinocchio::SE3 recomposed(pinocchio::rpy::rpyToMatrix(displacement.tail<3>()),
                                  displacement.head<3>());
  const Eigen::Matrix4d expected = scene->forwardKinematics(q, "tool0");
  ASSERT_TRUE((region * recomposed).toHomogeneousMatrix().isApprox(expected, 1.0e-9));
}

TEST_F(RoboPlanConstrainedRRTTest, UnboundedCoordinatesStayFree) {
  const auto maybe_q = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q.has_value());

  auto q = maybe_q.value();
  ASSERT_TRUE(projector->project(q));
  ASSERT_TRUE(projector->satisfies(q));

  // Position is unbounded here, so its residual must be exactly zero rather than merely small:
  // an unbounded coordinate contributes no rows to the projection at all.
  const auto error = constraint->computeError(q);
  ASSERT_EQ(error.head<3>().norm(), 0.0);

  // And the orientation must have been driven inside its bounds.
  const auto displacement = constraint->computeDisplacement(q);
  ASSERT_LE(std::abs(displacement(3)), 0.1 + constraint->getOrientationTolerance());
  ASSERT_LE(std::abs(displacement(4)), 0.1 + constraint->getOrientationTolerance());
}

TEST_F(RoboPlanConstrainedRRTTest, ProjectionLeavesConfigurationsInsideAlone) {
  const auto maybe_q = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q.has_value());

  auto q = maybe_q.value();
  ASSERT_TRUE(projector->project(q));

  // Projecting an already-satisfying configuration is a no-op: the residual is zero everywhere it
  // is inside the bounds, so there is nothing to correct and nothing to pull it toward.
  const auto q_before = q;
  ASSERT_TRUE(projector->project(q));
  ASSERT_TRUE(q.isApprox(q_before, 1.0e-12));
}

TEST_F(RoboPlanConstrainedRRTTest, PlanRejectsEndpointsOffTheConstraint) {
  // Draws from the scene RNG pinned by the fixture, so this configuration is one that projects.
  const auto maybe_q_on = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q_on.has_value());
  auto q_on = maybe_q_on.value();
  ASSERT_TRUE(projector->project(q_on));

  RRTOptions options;
  options.group_name = "arm";
  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  // A configuration with the tool nearly horizontal is far outside a 0.1 rad tilt bound.
  Eigen::VectorXd q_off = q_on;
  q_off(4) += 1.5;
  ASSERT_FALSE(projector->satisfies(q_off));

  JointConfiguration on, off;
  on.positions = q_on(q_indices);
  off.positions = q_off(q_indices);

  JointConfiguration goals[] = {on, off};

  ASSERT_FALSE(rrt->plan(off, on, constraints).has_value());
  ASSERT_FALSE(rrt->plan(on, off, constraints).has_value());

  // A single goal off the constraint fails a multi-goal request, and the error names it.
  const auto multi_result = rrt->planToAny(on, goals, constraints);
  ASSERT_FALSE(multi_result.has_value());
  EXPECT_NE(multi_result.error().find("Goal configuration 1 does not satisfy"), std::string::npos)
      << multi_result.error();
}

TEST_F(RoboPlanConstrainedRRTTest, PlannedPathStaysOnTheConstraint) {
  RRTOptions options;
  options.group_name = "arm";
  options.rrt_connect = true;
  options.max_connection_distance = 0.5;
  options.max_nodes = 20000;
  options.max_planning_time = 20.0;
  options.constraint_projection.path_step_size = 0.1;

  // Both endpoints must start on the constraint, so project them first. These draw from the scene
  // RNG pinned by the fixture, so both are configurations that project.
  const auto maybe_q_start = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q_start.has_value());
  auto q_start = maybe_q_start.value();
  ASSERT_TRUE(projector->project(q_start));

  const auto maybe_q_goal = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q_goal.has_value());
  auto q_goal = maybe_q_goal.value();
  ASSERT_TRUE(projector->project(q_goal));

  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);

  JointConfiguration start, goal;
  start.positions = q_start(q_indices);
  goal.positions = q_goal(q_indices);

  const auto maybe_path = rrt->plan(start, goal, constraints);
  ASSERT_TRUE(maybe_path.has_value()) << maybe_path.error();
  const auto& path = maybe_path.value();
  ASSERT_GE(path.positions.size(), 2);

  // Every waypoint, and every edge between them, must satisfy the constraint at the resolution the
  // planner checked. This is the guarantee that separates constrained planning from planning that
  // merely starts and ends on the constraint.
  for (size_t idx = 0; idx + 1 < path.positions.size(); ++idx) {
    const auto q_a = scene->toFullJointPositions("arm", path.positions[idx]);
    const auto q_b = scene->toFullJointPositions("arm", path.positions[idx + 1]);
    ASSERT_TRUE(projector->satisfies(q_a)) << "waypoint " << idx << " left the constraint";
    ASSERT_TRUE(projector->satisfiesAlongPath(q_a, q_b, options.collision_check_step_size))
        << "edge " << idx << " left the constraint";
  }
  ASSERT_TRUE(projector->satisfies(scene->toFullJointPositions("arm", path.positions.back())));
}

TEST_F(RoboPlanConstrainedRRTTest, ShortcuttingKeepsPathOnTheConstraint) {
  RRTOptions options;
  options.group_name = "arm";
  options.rrt_connect = true;
  options.max_connection_distance = 0.5;
  options.max_nodes = 20000;
  options.max_planning_time = 20.0;

  auto q_start = scene->randomCollisionFreePositions().value();
  ASSERT_TRUE(projector->project(q_start));
  auto q_goal = scene->randomCollisionFreePositions().value();
  ASSERT_TRUE(projector->project(q_goal));

  auto rrt = std::make_unique<RRT>(scene, options);
  rrt->setRngSeed(1234);
  JointConfiguration start, goal;
  start.positions = q_start(q_indices);
  goal.positions = q_goal(q_indices);
  const auto maybe_path = rrt->plan(start, goal, constraints);
  ASSERT_TRUE(maybe_path.has_value()) << maybe_path.error();

  PathShortcuttingOptions shortcut_options;
  shortcut_options.group_name = "arm";
  PathShortcutter shortcutter(scene, shortcut_options);
  const auto maybe_shortened = shortcutter.shortcut(maybe_path.value(), constraints);
  ASSERT_TRUE(maybe_shortened.has_value()) << maybe_shortened.error();
  const auto& path = *maybe_shortened;

  EXPECT_LT(computePathLength(*scene, "arm", path).value(),
            computePathLength(*scene, "arm", maybe_path.value()).value());
  ASSERT_TRUE(path.positions.front().isApprox(start.positions));
  ASSERT_TRUE(path.positions.back().isApprox(goal.positions));
  for (size_t idx = 0; idx + 1 < path.positions.size(); ++idx) {
    const auto q_a = scene->toFullJointPositions("arm", path.positions[idx]);
    const auto q_b = scene->toFullJointPositions("arm", path.positions[idx + 1]);
    ASSERT_TRUE(projector->satisfiesAlongPath(q_a, q_b, shortcut_options.max_step_size))
        << "edge " << idx << " left the constraint";
    ASSERT_FALSE(hasCollisionsAlongPath(*scene, q_a, q_b, shortcut_options.max_step_size));
  }
}

/// @brief Builds a constraint whose bounds are pinned, so its residual is its displacement.
std::shared_ptr<PoseConstraint> makePinnedConstraint(const std::shared_ptr<Scene>& scene,
                                                     const std::string& frame_name,
                                                     const std::string& reference_frame,
                                                     const Eigen::Matrix4d& tform) {
  return std::make_shared<PoseConstraint>(scene, "arm", frame_name, TaskSpaceVector::Zero(),
                                          TaskSpaceVector::Zero(), tform, reference_frame);
}

TEST_F(RoboPlanConstrainedRRTTest, ReferenceFrameMakesTheConstraintRelative) {
  const auto maybe_q = scene->randomCollisionFreePositions();
  ASSERT_TRUE(maybe_q.has_value());
  const auto& q = maybe_q.value();

  const Eigen::Matrix4d identity = Eigen::Matrix4d::Identity();
  auto relative = makePinnedConstraint(scene, "tool0", "wrist_1_link", identity);

  // The displacement must be the tool pose expressed in the reference frame, not in the world.
  const auto displacement = relative->computeDisplacement(q);
  const pinocchio::SE3 expected(
      Eigen::Matrix4d(scene->forwardKinematics(q, "tool0", "wrist_1_link")));
  ASSERT_TRUE(displacement.head<3>().isApprox(expected.translation(), 1.0e-9));
  ASSERT_TRUE(
      pinocchio::rpy::rpyToMatrix(displacement.tail<3>()).isApprox(expected.rotation(), 1.0e-9));

  // Joints upstream of both frames move them rigidly together, so they cannot change a relative
  // displacement. The first three UR5 joints are upstream of wrist_1_link, so their Jacobian
  // columns must vanish -- the property that separates a relative constraint from an absolute one.
  const auto v_indices = scene->getJointGroupInfo("arm").value().v_indices;
  Eigen::VectorXd error(6);
  Eigen::MatrixXd jacobian(6, v_indices.size());
  relative->computeErrorAndJacobian(q, error, jacobian);
  ASSERT_TRUE(jacobian.leftCols<3>().isZero(1.0e-9)) << jacobian;
  ASSERT_FALSE(jacobian.rightCols<3>().isZero(1.0e-9)) << jacobian;
}

}  // namespace roboplan
