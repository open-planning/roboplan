"""
Unit tests for the TOPP-RA path parameterization bindings in RoboPlan.
"""

import numpy as np
import pytest

from roboplan.core import (
    JointPath,
    Scene,
    loadJointLimitsConfig,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.toppra import PathParameterizerTOPPRA, SplineFittingMode, TOPPRAOptions

JOINT_NAMES = [
    "shoulder_pan_joint",
    "shoulder_lift_joint",
    "elbow_joint",
    "wrist_1_joint",
    "wrist_2_joint",
    "wrist_3_joint",
]


@pytest.fixture
def scene() -> Scene:
    models_dir = get_package_models_dir() / "ur_robot_model"
    description = loadUrdfSceneDescription(
        models_dir / "ur5_gripper.urdf", [get_package_share_dir()]
    )
    scene = Scene("test_scene", description)
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(models_dir / "ur5_config.yaml")
    )
    scene.importSrdf((models_dir / "ur5_gripper.srdf").read_text())
    return scene


@pytest.fixture
def short_path() -> JointPath:
    # Same waypoints as createTestPathShort() in the C++ tests.
    path = JointPath()
    path.joint_names = JOINT_NAMES
    path.positions = [
        np.array([-1.81545, -2.96566, 1.05139, -1.67655, -1.78886, 1.06137]),
        np.array([-1.81565, -2.96506, 1.05111, -1.6767, -1.78838, 1.06168]),
        np.array([-3.02021, 0.604097, -0.607038, -2.56699, 1.04115, 2.91201]),
    ]
    return path


@pytest.mark.parametrize(
    "mode",
    [
        SplineFittingMode.Hermite,
        SplineFittingMode.Cubic,
        SplineFittingMode.Adaptive,
        SplineFittingMode.LinearBlend,
    ],
)
def test_generate(scene: Scene, short_path: JointPath, mode: SplineFittingMode) -> None:
    dt = 0.01
    toppra = PathParameterizerTOPPRA(scene, "arm")
    traj = toppra.generate(short_path, TOPPRAOptions(dt=dt, mode=mode))

    assert traj.joint_names == JOINT_NAMES
    assert traj.times[0] == 0.0
    # Samples are dt apart, except that the last one lands exactly on the final time.
    steps = np.diff(traj.times)
    assert np.allclose(steps[:-1], dt)
    assert 0.0 < steps[-1] <= dt + 1e-12
    assert len(traj.positions) == len(traj.velocities) == len(traj.times)
    assert len(traj.accelerations) == len(traj.times)
    assert np.allclose(traj.positions[0], short_path.positions[0])
    assert np.allclose(traj.positions[-1], short_path.positions[-1])


def test_velocity_scale_slows_trajectory(scene: Scene, short_path: JointPath) -> None:
    toppra = PathParameterizerTOPPRA(scene, "arm")
    full = toppra.generate(short_path, TOPPRAOptions(velocity_scale=1.0))
    half = toppra.generate(short_path, TOPPRAOptions(velocity_scale=0.5))
    assert half.times[-1] > full.times[-1]


def test_options_constructor() -> None:
    options = TOPPRAOptions(
        dt=0.02,
        mode=SplineFittingMode.LinearBlend,
        velocity_scale=0.5,
        acceleration_scale=0.25,
        max_adaptive_iterations=3,
        max_adaptive_step_size=0.1,
        max_blend_deviation=0.02,
    )
    assert options.dt == 0.02
    assert options.mode == SplineFittingMode.LinearBlend
    assert options.velocity_scale == 0.5
    assert options.acceleration_scale == 0.25
    assert options.max_adaptive_iterations == 3
    assert options.max_adaptive_step_size == 0.1
    assert options.max_blend_deviation == 0.02


def test_generate_rejects_bad_input(scene: Scene, short_path: JointPath) -> None:
    toppra = PathParameterizerTOPPRA(scene, "arm")

    with pytest.raises(RuntimeError, match="Path must have at least 2 points"):
        toppra.generate(JointPath())

    bad_names = JointPath()
    bad_names.joint_names = ["fr3_joint1", "fr3_joint2"]
    bad_names.positions = short_path.positions
    with pytest.raises(RuntimeError, match="joint names do not match"):
        toppra.generate(bad_names)

    for dt in (0.0, -0.1):
        with pytest.raises(RuntimeError, match="dt must be strictly positive"):
            toppra.generate(short_path, TOPPRAOptions(dt=dt))

    for scale in (-0.1, 0.0, 1.1):
        with pytest.raises(RuntimeError, match="Velocity scale"):
            toppra.generate(short_path, TOPPRAOptions(velocity_scale=scale))
        with pytest.raises(RuntimeError, match="Acceleration scale"):
            toppra.generate(short_path, TOPPRAOptions(acceleration_scale=scale))
