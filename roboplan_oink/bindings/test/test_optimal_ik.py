"""
Unit tests for the optimal IK solver in RoboPlan.
"""

import numpy as np
import pytest

from roboplan.core import (
    CartesianConfiguration,
    PoseConstraint,
    Scene,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.optimal_ik import (
    ConfigurationTask,
    ConfigurationTaskOptions,
    FrameTask,
    IterativeSolveOptions,
    Oink,
    VelocityLimit,
)


def test_solve_iterative_ik_restart_options() -> None:
    model_dir = get_package_models_dir() / "ur_robot_model"
    description = loadUrdfSceneDescription(
        model_dir / "ur5_gripper.urdf", [get_package_share_dir()]
    )
    scene = Scene("test_scene", description)
    scene.importSrdf((model_dir / "ur5_gripper.srdf").read_text())
    oink = Oink(scene, "arm")
    oink.setRngSeed(42)
    q_arm = np.array([0.0, -1.0, 1.0, -1.5, -1.5, 0.0])
    q_start = scene.toFullJointPositions("arm", q_arm)

    # The start reaches the goal, but the solution constraint requires the tool to be elsewhere.
    tform = scene.forwardKinematics(q_start, "tool0")
    goal = FrameTask(oink, scene, CartesianConfiguration("", "tool0", tform))
    tform_away = tform.copy()
    tform_away[2, 3] += 0.5
    posture = ConfigurationTask(
        oink,
        np.zeros(6),
        np.ones(6),
        ConfigurationTaskOptions(priority=2, retarget_each_attempt=True),
    )

    limits = [VelocityLimit(oink, 1.0, np.full(6, 0.5))]

    options = IterativeSolveOptions()
    options.max_time = 10.0
    options.max_restarts = 1
    options.restart_fixed_joints = ["shoulder_pan_joint"]
    options.solution_constraints = [
        PoseConstraint(scene, "", "tool0", np.zeros(6), np.zeros(6), tform_away)
    ]
    with pytest.raises(RuntimeError, match="solution constraint 0"):
        oink.solveIterativeIk(q_start, [goal], [posture], limits, options=options)

    # The posture was retargeted to the restart, which only randomized the other joints.
    assert posture.target_q[0] == q_arm[0]
    assert np.all(posture.target_q[1:] != q_arm[1:])
