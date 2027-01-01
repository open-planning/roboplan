#include <gtest/gtest.h>
#include <memory>

#include <Eigen/Dense>
#include <pinocchio/algorithm/center-of-mass.hpp>

#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_oink/optimal_ik.hpp>
#include <roboplan_oink/tasks/center_of_mass.hpp>

namespace roboplan {

TEST(CenterOfMassTaskTest, MovesTheCenterOfMassToItsTarget) {
  const auto model_prefix = example_models::get_package_models_dir();
  Scene scene("test_scene",
              loadUrdfSceneDescription(model_prefix / "ur_robot_model" / "ur5_gripper.urdf",
                                       {example_models::get_package_share_dir()}));
  ASSERT_TRUE(scene.importSrdf(loadTextFile(model_prefix / "ur_robot_model" / "ur5_gripper.srdf"))
                  .has_value());
  Oink oink(scene, "arm");

  const Eigen::VectorXd q_start{{0.3, -1.2, 1.0, -0.4, 0.5, 0.1}};
  pinocchio::Data data(scene.getModel());
  const Eigen::Vector3d com_start = pinocchio::centerOfMass(scene.getModel(), data, q_start);

  // Only x and y are tracked, so the height is free to change.
  CenterOfMassTaskOptions options;
  options.cost = Eigen::Vector3d(1.0, 1.0, 0.0);
  const Eigen::Vector3d target = com_start + Eigen::Vector3d(0.05, -0.05, 10.0);
  const auto task = std::make_shared<CenterOfMassTask>(oink, target, options);

  IterativeSolveOptions solve_options;
  solve_options.max_restarts = 0;
  const auto solution = oink.solveIterativeIk(q_start, {task}, {}, {}, {}, solve_options);
  ASSERT_TRUE(solution.has_value()) << solution.error();
  const Eigen::Vector3d com = pinocchio::centerOfMass(scene.getModel(), data, solution.value());
  EXPECT_NEAR(com.x(), target.x(), options.tolerance);
  EXPECT_NEAR(com.y(), target.y(), options.tolerance);
}

}  // namespace roboplan
