#include <filesystem>
#include <iostream>
#include <memory>
#include <numbers>
#include <stdexcept>
#include <vector>

#include <roboplan/core/path_utils.hpp>
#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_rrt/rrt.hpp>
#include <roboplan_toppra/toppra.hpp>

using namespace roboplan;

int main(int /*argc*/, char* /*argv*/[]) {
  const auto share_prefix = example_models::get_package_share_dir();
  const auto model_dir = example_models::get_package_models_dir() / "kinova_robot_model";
  const auto urdf_path = model_dir / "kinova_robotiq.urdf";
  const auto yaml_config_path = model_dir / "kinova_robotiq_config.yaml";
  const std::vector<std::filesystem::path> package_paths = {share_prefix};

  // Build the scene from URDF alone (no SRDF).
  const auto description = loadUrdfSceneDescription(urdf_path, package_paths);
  auto scene = std::make_shared<Scene>("urdf_only_scene", description);

  // URDF specifies position and velocity limits only; load acceleration/jerk overrides for TOPP-RA.
  scene->importJointLimitsFromConfig(loadJointLimitsConfig(yaml_config_path));

  // Define the planning group and a named state (radians, even for continuous joints).
  if (const auto added = scene->addGroupFromChain("arm", "base_link", "end_effector_link");
      !added) {
    throw std::runtime_error(added.error());
  }
  if (const auto added = scene->addNamedJointState("arm", "home",
                                                   {
                                                       {"joint_1", {0.0}},
                                                       {"joint_2", {0.26}},
                                                       {"joint_3", {std::numbers::pi}},
                                                       {"joint_4", {-2.27}},
                                                       {"joint_5", {0.0}},
                                                       {"joint_6", {0.96}},
                                                       {"joint_7", {std::numbers::pi / 2.0}},
                                                   });
      !added) {
    throw std::runtime_error(added.error());
  }

  const auto maybe_q_home = scene->getNamedJointStatePositions("arm", "home");
  if (!maybe_q_home) {
    throw std::runtime_error(maybe_q_home.error());
  }
  const auto& q_home = *maybe_q_home;

  // Without an SRDF, all self-collision pairs start enabled.
  std::cout << "Colliding pairs initially: " << scene->getCollidingPairs(q_home).size() << "\n";
  if (const auto allowed = scene->allowAdjacentLinkCollisions(); !allowed) {
    throw std::runtime_error(allowed.error());
  }
  const auto remaining_pairs = scene->getCollidingPairs(q_home);
  std::cout << "Colliding pairs after allowAdjacentLinkCollisions(): " << remaining_pairs.size()
            << "\n";
  for (const auto& pair : remaining_pairs) {
    std::cout << "  " << collidingPairToString(pair) << "\n";
  }
  if (const auto disabled = scene->setCollisions(remaining_pairs, false); !disabled) {
    throw std::runtime_error(disabled.error());
  }
  std::cout << "Collisions at home after setCollisions(): "
            << (scene->hasCollisions(q_home) ? "true" : "false") << "\n";
  std::cout << *scene;

  // Plan, shortcut, and time-parameterize a motion using the configured arm group.
  const auto arm_info = scene->getJointGroupInfo("arm").value();
  scene->setRngSeed(0);
  scene->setJointPositions(q_home);
  const auto maybe_q_goal = scene->randomCollisionFreePositions(arm_info.joint_names, q_home);
  if (!maybe_q_goal) {
    std::cerr << "Failed to sample a collision-free goal configuration\n";
    return 1;
  }

  JointConfiguration start{
      .joint_names = arm_info.joint_names,
      .positions = q_home(arm_info.q_indices),
  };
  JointConfiguration goal{
      .joint_names = arm_info.joint_names,
      .positions = (*maybe_q_goal)(arm_info.q_indices),
  };

  RRTOptions rrt_options;
  rrt_options.group_name = "arm";
  rrt_options.max_connection_distance = 3.0;
  rrt_options.collision_check_step_size = 0.05;
  rrt_options.max_nodes = 2000;
  rrt_options.max_planning_time = 5.0;
  rrt_options.rrt_connect = true;
  RRT rrt(scene, rrt_options);
  rrt.setRngSeed(0);

  const auto maybe_path = rrt.plan(start, goal);
  if (!maybe_path) {
    std::cerr << "Failed to plan path: " << maybe_path.error() << "\n";
    return 1;
  }

  PathShortcuttingOptions shortcutting_options;
  shortcutting_options.group_name = "arm";
  shortcutting_options.max_step_size = rrt_options.collision_check_step_size;
  shortcutting_options.max_iters = 100;
  PathShortcutter shortcutter(scene, shortcutting_options);
  const auto maybe_short_path = shortcutter.shortcut(*maybe_path);
  if (!maybe_short_path) {
    std::cerr << "Shortcutting failed: " << maybe_short_path.error() << "\n";
    return 1;
  }

  PathParameterizerTOPPRA toppra(scene, "arm");
  TOPPRAOptions toppra_options;
  toppra_options.dt = 0.01;
  toppra_options.mode = SplineFittingMode::Hermite;
  const auto maybe_traj = toppra.generate(*maybe_short_path, toppra_options);
  if (!maybe_traj) {
    std::cerr << "Failed to generate trajectory: " << maybe_traj.error() << "\n";
    return 1;
  }

  std::cout << "Planned " << maybe_path->positions.size() << " waypoints (shortcut to "
            << maybe_short_path->positions.size()
            << "), trajectory duration: " << maybe_traj->times.back() << " s\n";
  return 0;
}
