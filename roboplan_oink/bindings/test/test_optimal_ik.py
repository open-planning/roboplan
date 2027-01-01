"""
Unit tests for the optimal IK solver in RoboPlan.
"""

import numpy as np
import pytest

from roboplan.core import (
    CartesianConfiguration,
    Scene,
    SceneContext,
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

    # The goal is out of reach, so every attempt fails.
    tform = scene.forwardKinematics(q_start, "tool0")
    tform[2, 3] += 10.0
    goal = FrameTask(oink, scene, CartesianConfiguration("", "tool0", tform))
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
    assert options.restart_sampler is None
    sampled = []

    def sample_restart(q: np.ndarray, context: SceneContext) -> np.ndarray | None:
        np.testing.assert_array_equal(q, q_start)
        sampled.append(
            context.randomCollisionFreePositions(scene.getJointNames()[1:6], q)
        )
        return sampled[-1]

    options.restart_sampler = sample_restart
    with pytest.raises(RuntimeError, match="failed within 2 attempts"):
        oink.solveIterativeIk(q_start, [goal], [posture], limits, options=options)

    # The posture was retargeted to the restart, which came from the sampler.
    assert len(sampled) == 1
    np.testing.assert_array_equal(posture.target_q, sampled[0][oink.q_indices])
    assert posture.target_q[0] == q_arm[0]
    assert np.all(posture.target_q[1:] != q_arm[1:])

    # Errors in the sampler reach the caller, and None restores the default.
    def failing_sampler(q: np.ndarray, context: SceneContext) -> None:
        raise ValueError("sampler error")

    options.restart_sampler = failing_sampler
    with pytest.raises(ValueError, match="sampler error"):
        oink.solveIterativeIk(q_start, [goal], [posture], limits, options=options)
    options.restart_sampler = None
    assert options.restart_sampler is None
