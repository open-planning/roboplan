"""
Unit tests for the optimal IK solver in RoboPlan.
"""

import numpy as np
import pytest

from roboplan.core import (
    CartesianConfiguration,
    Scene,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.optimal_ik import (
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

    # The velocity limit keeps one iteration from getting from the start to the goal.
    q_start = scene.toFullJointPositions(
        "arm", np.array([0.0, -3.0, 3.0, -3.0, 0.0, 0.0])
    )
    q_goal = scene.toFullJointPositions(
        "arm", np.array([1.5, -0.5, 0.5, -0.5, 1.0, 0.0])
    )
    tform = scene.forwardKinematics(q_goal, "tool0")
    goal = FrameTask(oink, scene, CartesianConfiguration("", "tool0", tform))
    limits = [VelocityLimit(oink, 1.0, np.full(6, 0.5))]

    options = IterativeSolveOptions()
    options.max_iters = 1
    options.max_time = 10.0
    options.max_restarts = 1
    assert options.restart_sampler is None
    q_starts = []

    def sample_restart(q: np.ndarray) -> np.ndarray | None:
        q_starts.append(q)
        return q_goal

    # The sampler returns a solution, so the restart must stay at it.
    options.restart_sampler = sample_restart
    solution = oink.solveIterativeIk(q_start, [goal], [], limits, options=options)
    assert len(q_starts) == 1
    np.testing.assert_array_equal(q_starts[0], q_start)
    np.testing.assert_allclose(solution, q_goal, atol=1e-3)

    # Errors in the sampler reach the caller, and None restores the default.
    def failing_sampler(q: np.ndarray) -> None:
        raise ValueError("sampler error")

    options.restart_sampler = failing_sampler
    with pytest.raises(ValueError, match="sampler error"):
        oink.solveIterativeIk(q_start, [goal], [], limits, options=options)
    options.restart_sampler = None
    assert options.restart_sampler is None
