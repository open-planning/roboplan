#include <filesystem>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <vector>

#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_ruckig/ruckig.hpp>

using namespace roboplan;

int main(int /*argc*/, char* /*argv*/[]) {
  const auto share_prefix = example_models::get_package_share_dir();
  const auto model_prefix = share_prefix / "roboplan_example_models" / "models" / "ur_robot_model";
  const auto description =
      loadUrdfSceneDescription(model_prefix / "ur5_gripper.urdf", {share_prefix});
  auto scene = std::make_shared<Scene>("example_ruckig_scene", description);
  scene->importJointLimitsFromConfig(loadJointLimitsConfig(model_prefix / "ur5_config.yaml"));
  if (const auto imported = scene->importSrdf(loadTextFile(model_prefix / "ur5_gripper.srdf"));
      !imported) {
    throw std::runtime_error(imported.error());
  }

  RuckigOptions options;
  options.dt = 0.01;
  TrajectoryGeneratorRuckig ruckig(scene, "arm", options);

  // 1. Offline point-to-point jerk-limited trajectory.
  JointConfiguration start;
  start.joint_names = ruckig.getJointNames();
  start.positions = Eigen::VectorXd::Zero(6);

  JointConfiguration target_a;
  target_a.joint_names = ruckig.getJointNames();
  target_a.positions = Eigen::VectorXd(6);
  target_a.positions << 0.8, -0.5, 0.7, -0.4, 0.6, -0.9;

  const auto maybe_traj = ruckig.generate(start, target_a);
  if (!maybe_traj) {
    std::cerr << "Offline generation failed: " << maybe_traj.error() << '\n';
    return 1;
  }
  std::cout << "Generated offline jerk-limited trajectory with " << maybe_traj->times.size()
            << " samples (duration: " << maybe_traj->times.back() << " s).\n";

  // 2. Online closed-loop tracking with mid-motion target retargeting.
  JointConfiguration target_b;
  target_b.joint_names = ruckig.getJointNames();
  target_b.positions = Eigen::VectorXd(6);
  target_b.positions << -0.5, -0.8, 1.0, -0.6, -0.4, 0.5;

  JointConfiguration current = start;
  int steps = 0;
  int recalcs = 0;
  constexpr int k_max_steps = 2000;
  for (; steps < k_max_steps; ++steps) {
    const auto& active_target = (steps >= 40) ? target_b : target_a;
    const auto maybe_step = ruckig.update(current, active_target);
    if (!maybe_step) {
      std::cerr << "Online update failed: " << maybe_step.error() << '\n';
      return 1;
    }
    if (maybe_step->new_calculation) {
      ++recalcs;
      std::cout << "Step " << steps
                << ": recalculated trajectory (duration: " << maybe_step->duration << " s).\n";
    }
    current = maybe_step->state;
    if (steps >= 40 && maybe_step->status == RuckigStatus::Finished) {
      std::cout << "Reached retargeted goal in " << (steps + 1) << " steps (" << recalcs
                << " calculations).\n";
      break;
    }
  }

  return 0;
}
