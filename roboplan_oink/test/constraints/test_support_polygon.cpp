#include <gtest/gtest.h>
#include <memory>
#include <stdexcept>

#include <pinocchio/algorithm/center-of-mass.hpp>

#include <roboplan/core/scene.hpp>
#include <roboplan_example_models/resources.hpp>
#include <roboplan_oink/constraints/support_polygon.hpp>
#include <roboplan_oink/optimal_ik.hpp>
#include <roboplan_oink/tasks/configuration.hpp>

namespace roboplan {

TEST(SupportPolygonConstraintTest, BringsTheCenterOfMassInsideThePolygon) {
  const auto model_prefix = example_models::get_package_models_dir();
  Scene scene("test_scene",
              loadUrdfSceneDescription(model_prefix / "ur_robot_model" / "ur5_gripper.urdf",
                                       {example_models::get_package_share_dir()}));
  ASSERT_TRUE(scene.importSrdf(loadTextFile(model_prefix / "ur_robot_model" / "ur5_gripper.srdf"))
                  .has_value());
  Oink oink(scene, "arm");

  const Eigen::VectorXd q_start{{0.3, -1.2, 1.0, -0.4, 0.5, 0.1}};
  pinocchio::Data data(scene.getModel());
  const Eigen::Vector2d com_start =
      pinocchio::centerOfMass(scene.getModel(), data, q_start).head<2>();

  EXPECT_THROW(SupportPolygonConstraint(oink, Eigen::MatrixX2d::Zero(4, 2)), std::runtime_error);

  // A triangle whose nearest edge, after the margin, is 5 cm from where the center of mass starts.
  const double margin = 0.01;
  Eigen::MatrixX2d contact_points(3, 2);
  contact_points << 0.04, -0.1, 0.04, 0.1, 0.3, 0.0;
  contact_points.rowwise() += com_start.transpose();
  const auto constraint = std::make_shared<SupportPolygonConstraint>(oink, contact_points, margin);
  const auto posture = std::make_shared<ConfigurationTask>(
      oink, q_start, Eigen::VectorXd::Constant(oink.num_variables, 1.0e-3));

  IterativeSolveOptions solve_options;
  solve_options.max_restarts = 0;
  const auto solution =
      oink.solveIterativeIk(q_start, {}, {posture}, {constraint}, {}, solve_options);
  ASSERT_TRUE(solution.has_value()) << solution.error();
  const Eigen::Vector2d com =
      pinocchio::centerOfMass(scene.getModel(), data, solution.value()).head<2>();
  EXPECT_LE((constraint->A * com - constraint->b).maxCoeff(), 1.0e-4);
  // The posture task keeps it from moving further than it has to.
  EXPECT_NEAR(com.x() - com_start.x(), 0.05, 5.0e-3);
}

}  // namespace roboplan
