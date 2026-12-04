"""
Unit tests for the Cartesian (frame) velocity limit of OInK.
"""

import numpy as np
import pytest

from roboplan.core import CartesianConfiguration, Scene, loadUrdfSceneDescription
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.optimal_ik import FrameTask, FrameVelocityLimit, Oink

DT = 0.01
TIP_FRAME = "tool0"


@pytest.fixture
def scene() -> Scene:
    models_dir = get_package_models_dir()
    description = loadUrdfSceneDescription(
        models_dir / "ur_robot_model" / "ur5_gripper.urdf", [get_package_share_dir()]
    )
    scene = Scene("test_scene", description)
    scene.importSrdf((models_dir / "ur_robot_model" / "ur5_gripper.srdf").read_text())
    q = scene.getCurrentJointPositions()
    q[:6] = [0.3, -1.2, 1.4, -1.0, -1.5, 0.2]
    scene.setJointPositions(q)
    return scene


def far_target_task(oink: Oink, scene: Scene) -> FrameTask:
    target = CartesianConfiguration()
    target.tip_frame = TIP_FRAME
    tform = scene.forwardKinematics(scene.getCurrentJointPositions(), TIP_FRAME)
    tform[:3, 3] += [0.3, -0.3, 0.3]
    target.tform = tform
    return FrameTask(oink, scene, target)


def tool_translation(scene: Scene, q0: np.ndarray, q1: np.ndarray) -> np.ndarray:
    """Translation of the tool from q0 to q1, in world axes."""
    T0 = scene.forwardKinematics(q0, TIP_FRAME)
    T1 = scene.forwardKinematics(q1, TIP_FRAME)
    return T1[:3, 3] - T0[:3, 3]


def test_frame_velocity_limit_construction(scene: Scene) -> None:
    oink = Oink(scene, "arm")
    v_max = np.array([0.1, 0.2, 0.3, 1.0, np.inf, 3.0])
    limit = FrameVelocityLimit(oink, scene, TIP_FRAME, DT, v_max)
    assert limit.frame_name == TIP_FRAME
    assert limit.dt == DT
    np.testing.assert_array_equal(limit.v_max, v_max)

    with pytest.raises(RuntimeError):
        FrameVelocityLimit(oink, scene, "not_a_frame", DT, v_max)
    with pytest.raises(ValueError):
        FrameVelocityLimit(oink, scene, TIP_FRAME, 0.0, v_max)
    with pytest.raises(ValueError):
        FrameVelocityLimit(oink, scene, TIP_FRAME, DT, -v_max)


def test_frame_velocity_limit_bounds_tool_speed(scene: Scene) -> None:
    oink = Oink(scene, "arm")
    tasks = [far_target_task(oink, scene)]
    v_max = np.array([0.2, 0.2, 0.2, np.inf, np.inf, np.inf])
    constraints = [FrameVelocityLimit(oink, scene, TIP_FRAME, DT, v_max)]

    q = scene.getCurrentJointPositions()
    q_start = q.copy()
    delta_q = np.zeros(len(oink.v_indices))
    delta_q_full = np.zeros(len(q))
    for _ in range(50):
        oink.solveIk(q, tasks, constraints, [], delta_q, 1e-6)
        delta_q_full[oink.v_indices] = delta_q
        q_next = scene.integrate(q, delta_q_full)
        # Up to the linearization error of one small step.
        assert np.all(
            np.abs(tool_translation(scene, q, q_next)) <= 1.01 * DT * v_max[:3]
        )
        q = q_next

    # The tool still made progress toward the target, at the limited speed.
    direction = np.array([1.0, -1.0, 1.0]) / np.sqrt(3.0)
    assert tool_translation(scene, q_start, q) @ direction > 0.5 * 50 * DT * v_max[0]
