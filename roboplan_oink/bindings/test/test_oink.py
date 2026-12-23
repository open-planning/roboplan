"""
Unit tests for the Oink optimal IK solver bindings in RoboPlan.
"""

import numpy as np
import pinocchio as pin
import pytest

from roboplan.core import (
    CartesianConfiguration,
    Scene,
    loadJointLimitsConfig,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.optimal_ik import (
    AccelerationLimit,
    ConfigurationTask,
    ConfigurationTaskOptions,
    ConstraintAxisSelection,
    FrameTask,
    FrameTaskOptions,
    IterativeSolveOptions,
    Oink,
    PositionBarrier,
    PositionLimit,
    RelativePoseConstraint,
    SelfCollisionBarrier,
    SelfCollisionBarrierOptions,
    VelocityLimit,
)

DT = 0.01
Q_HOME = np.array([0.0, -1.5, 1.5, -1.5, -1.5, 0.0])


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
    scene.setJointPositions(Q_HOME)
    return scene


@pytest.fixture
def oink(scene: Scene) -> Oink:
    return Oink(scene)


def tool_target(scene: Scene, q: np.ndarray) -> CartesianConfiguration:
    target = CartesianConfiguration()
    target.base_frame = "base_link"
    target.tip_frame = "tool0"
    target.tform = scene.forwardKinematics(q, "tool0", "base_link")
    return target


def test_frame_task_iterative_solve_reaches_target(scene: Scene, oink: Oink) -> None:
    q_goal = Q_HOME + 0.2
    target = tool_target(scene, q_goal)
    options = FrameTaskOptions(position_tolerance=1e-3, orientation_tolerance=1e-3)
    task = FrameTask(oink, scene, target, options)
    assert task.frame_name == "tool0"

    oink.setRngSeed(1234)
    q = oink.solveIterativeIk(Q_HOME, [task], constraints=[PositionLimit(oink)])

    reached = scene.forwardKinematics(q, "tool0", "base_link")
    assert np.linalg.norm(reached[:3, 3] - target.tform[:3, 3]) <= 1e-3
    assert np.linalg.norm(pin.log3(reached[:3, :3].T @ target.tform[:3, :3])) <= 1e-3


def test_frame_task_set_target(scene: Scene, oink: Oink) -> None:
    task = FrameTask(oink, scene, tool_target(scene, Q_HOME))
    tform = scene.forwardKinematics(Q_HOME + 0.1, "tool0", "base_link")
    task.setTargetFrameTransform(tform)
    assert np.allclose(task.target_pose.tform, tform)


def test_configuration_task_step_reaches_target(scene: Scene, oink: Oink) -> None:
    target_q = Q_HOME + 0.05
    task = ConfigurationTask(
        oink, target_q, np.ones(oink.num_variables), ConfigurationTaskOptions()
    )
    delta_q = np.zeros(oink.num_variables)
    oink.solveIk(scene, [task], delta_q)
    # With unit gain and no constraints, one step closes the whole joint error.
    assert np.allclose(delta_q, target_q - Q_HOME, atol=1e-6)


def test_configuration_task_rejects_bad_input(oink: Oink) -> None:
    weights = np.ones(oink.num_variables)
    with pytest.raises(ValueError):
        ConfigurationTask(oink, Q_HOME, -weights)
    task = ConfigurationTask(oink, Q_HOME, weights)
    with pytest.raises(ValueError):
        task.setTargetConfiguration(np.zeros(oink.num_variables + 1))
    new_target = Q_HOME + 0.1
    task.setTargetConfiguration(new_target)
    assert np.allclose(task.target_q, new_target)


def test_velocity_limit_bounds_step(scene: Scene, oink: Oink) -> None:
    task = ConfigurationTask(oink, Q_HOME + 1.0, np.ones(oink.num_variables))
    v_max = np.full(oink.num_variables, 0.5)
    limit = VelocityLimit(oink, DT, v_max)
    assert limit.dt == DT

    delta_q = np.zeros(oink.num_variables)
    oink.solveIk(scene, [task], [limit], delta_q)
    assert np.all(np.abs(delta_q) <= v_max * DT + oink.settings.eps_abs)

    with pytest.raises(ValueError):
        VelocityLimit(oink, DT, np.ones(oink.num_variables - 1))


def test_position_limit_keeps_joints_inside(scene: Scene, oink: Oink) -> None:
    lower, upper = scene.getPositionLimitVectors()
    task = ConfigurationTask(oink, upper + 1.0, np.ones(oink.num_variables))
    delta_q = np.zeros(oink.num_variables)
    oink.solveIk(scene, [task], [PositionLimit(oink)], delta_q)
    q_next = scene.integrate(Q_HOME, delta_q)
    assert np.all(q_next <= upper + oink.settings.eps_abs)
    assert np.all(q_next >= lower - oink.settings.eps_abs)


def test_acceleration_limit_bounds_velocity_change(scene: Scene, oink: Oink) -> None:
    a_max = np.full(oink.num_variables, 2.0)
    limit = AccelerationLimit(oink, DT, a_max)
    limit.reset()
    assert np.allclose(limit.delta_q_prev, 0.0)
    assert limit.delta_q_target is None

    task = ConfigurationTask(oink, Q_HOME + 1.0, np.ones(oink.num_variables))
    delta_q = np.zeros(oink.num_variables)
    oink.solveIk(scene, [task], [limit], delta_q)
    # Starting from rest, the displacement can grow by at most a_max * dt^2.
    assert np.all(np.abs(delta_q) <= a_max * DT**2 + oink.settings.eps_abs)

    limit.setLastVelocity(delta_q / DT)
    assert np.allclose(limit.delta_q_prev, delta_q)
    limit.setTargetDisplacement(np.ones(oink.num_variables))
    assert limit.delta_q_target is not None
    limit.clearTargetDisplacement()
    assert limit.delta_q_target is None

    with pytest.raises(ValueError):
        AccelerationLimit(oink, 0.0, a_max)
    with pytest.raises(ValueError):
        AccelerationLimit(oink, DT, -a_max)


def test_relative_pose_constraint(scene: Scene, oink: Oink) -> None:
    target_pose = scene.forwardKinematics(Q_HOME, "tool0", "base_link")
    constraint = RelativePoseConstraint(oink, scene, "base_link", "tool0", target_pose)
    assert constraint.frame_a == "base_link"
    assert constraint.frame_b == "tool0"

    # Holding the tool pose while asking the joints to move must leave the tool in place.
    task = ConfigurationTask(oink, Q_HOME + 0.1, np.full(oink.num_variables, 1e-3))
    delta_q = np.zeros(oink.num_variables)
    oink.solveIk(scene, [task], [constraint], delta_q, 1e-6)
    q_next = scene.integrate(Q_HOME, delta_q)
    moved = scene.forwardKinematics(q_next, "tool0", "base_link")
    assert np.linalg.norm(moved[:3, 3] - target_pose[:3, 3]) <= 1e-4

    with pytest.raises(RuntimeError):
        RelativePoseConstraint(oink, scene, "base_link", "not_a_frame", target_pose)
    with pytest.raises(ValueError):
        RelativePoseConstraint(oink, scene, "base_link", "tool0", target_pose, gain=0.0)


def test_position_barrier_keeps_tool_in_box(scene: Scene, oink: Oink) -> None:
    # Port of the C++ EnforceBarriersPreventsViolation test: drive the tool out of a box whose
    # +x face is 2 cm away, and check that solveIk() plus enforceBarriers() keeps it inside.
    pose = scene.forwardKinematics(Q_HOME, "tool0")
    half_size = 0.1
    center = pose[:3, 3].copy()
    center[0] -= half_size - 0.02
    p_min, p_max = center - half_size, center + half_size
    barrier = PositionBarrier(
        oink,
        scene,
        "tool0",
        p_min,
        p_max,
        DT,
        ConstraintAxisSelection(),
        gain=5.0,
        safe_displacement_gain=1.0,
        safety_margin=0.01,
    )
    assert barrier.frame_name == "tool0"

    target = CartesianConfiguration()
    target.tip_frame = "tool0"
    target.tform = pose.copy()
    target.tform[0, 3] += 0.5
    task = FrameTask(
        oink,
        scene,
        target,
        FrameTaskOptions(orientation_cost=0.1, task_gain=2.0, lm_damping=0.01),
    )
    limit = VelocityLimit(oink, DT, np.full(oink.num_variables, 1.5))

    q = Q_HOME.copy()
    for _ in range(100):
        scene.setJointPositions(q)
        delta_q = np.zeros(oink.num_variables)
        oink.solveIk(scene, [task], [limit], [barrier], delta_q, 1e-6)
        oink.enforceBarriers(scene, [barrier], delta_q)
        q = scene.integrate(q, delta_q)
        position = scene.forwardKinematics(q, "tool0")[:3, 3]
        assert np.all(position <= p_max + 1e-3)
        assert np.all(position >= p_min - 1e-3)

    with pytest.raises(ValueError):
        PositionBarrier(oink, scene, "tool0", p_max, p_min, DT)


def test_self_collision_barrier(scene: Scene, oink: Oink) -> None:
    barrier = SelfCollisionBarrier(
        oink, scene, DT, SelfCollisionBarrierOptions(n_collision_pairs=1000, d_min=0.03)
    )
    assert 0 < barrier.n_collision_pairs < 1000
    assert barrier.d_min == 0.03

    task = ConfigurationTask(oink, Q_HOME + 0.1, np.ones(oink.num_variables))
    delta_q = np.zeros(oink.num_variables)
    oink.solveIk(scene, [task], [barrier], delta_q)
    assert not scene.hasCollisions(scene.integrate(Q_HOME, delta_q))

    with pytest.raises(ValueError):
        SelfCollisionBarrier(oink, scene, DT, SelfCollisionBarrierOptions(d_min=-0.01))
    with pytest.raises(ValueError):
        SelfCollisionBarrier(
            oink, scene, DT, SelfCollisionBarrierOptions(n_collision_pairs=0)
        )


def test_solve_iterative_ik_failure_raises(scene: Scene, oink: Oink) -> None:
    # A target 10 m away is unreachable for the UR5.
    target = tool_target(scene, Q_HOME)
    target.tform[0, 3] += 10.0
    options = IterativeSolveOptions()
    options.max_restarts = 0
    options.max_iters = 20
    with pytest.raises(RuntimeError, match="Iterative IK solve failed"):
        oink.solveIterativeIk(Q_HOME, [FrameTask(oink, scene, target)], options=options)
