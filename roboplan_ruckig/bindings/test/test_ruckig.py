"""
Unit tests for Ruckig jerk-limited trajectory generation in RoboPlan.
"""

import numpy as np
import pytest

from roboplan.core import (
    Box,
    JointConfiguration,
    Scene,
    collapseContinuousJointPositions,
    expandContinuousJointPositions,
    loadJointLimitsConfig,
    loadUrdfSceneDescription,
    loadUrdfSceneDescriptionFromXml,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.ruckig import (
    RuckigControlInterface,
    RuckigDurationDiscretization,
    RuckigOptions,
    RuckigStatus,
    RuckigSynchronization,
    TrajectoryGeneratorRuckig,
)


def _load_ur5_scene(load_limits: bool = True) -> Scene:
    models_dir = get_package_models_dir() / "ur_robot_model"
    description = loadUrdfSceneDescription(
        models_dir / "ur5_gripper.urdf", [get_package_share_dir()]
    )
    scene = Scene("ur5_test_scene", description)
    if load_limits:
        scene.importJointLimitsFromConfig(
            loadJointLimitsConfig(models_dir / "ur5_config.yaml")
        )
    scene.importSrdf((models_dir / "ur5_gripper.srdf").read_text())
    return scene


def _load_kinova_scene() -> Scene:
    models_dir = get_package_models_dir() / "kinova_robot_model"
    description = loadUrdfSceneDescription(
        models_dir / "kinova_robotiq.urdf", [get_package_share_dir()]
    )
    scene = Scene("kinova_test_scene", description)
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(models_dir / "kinova_robotiq_config.yaml")
    )
    scene.importSrdf((models_dir / "kinova_robotiq.srdf").read_text())
    return scene


def test_generate_rest_to_rest_respects_limits() -> None:
    scene = _load_ur5_scene()
    opts = RuckigOptions(dt=0.01)
    gen = TrajectoryGeneratorRuckig(scene, "arm", opts)

    start = JointConfiguration()
    start.joint_names = gen.getJointNames()
    start.positions = np.zeros(6)

    target = JointConfiguration()
    target.joint_names = gen.getJointNames()
    target.positions = np.array([0.8, -0.5, 0.7, -0.4, 0.6, -0.9])

    traj = gen.generate(start, target)
    assert traj.times[0] == pytest.approx(0.0)
    assert np.allclose(traj.positions[0], start.positions, atol=1e-4)
    assert np.allclose(traj.positions[-1], target.positions, atol=1e-4)
    assert np.allclose(traj.velocities[-1], np.zeros(6), atol=1e-4)
    assert np.allclose(traj.accelerations[-1], np.zeros(6), atol=1e-4)

    _, v_max = scene.getVelocityLimitVectors("arm")
    _, a_max = scene.getAccelerationLimitVectors("arm")
    _, j_max = scene.getJerkLimitVectors("arm")

    for i in range(len(traj.times)):
        assert np.all(np.abs(traj.velocities[i]) <= v_max + 1e-4)
        assert np.all(np.abs(traj.accelerations[i]) <= a_max + 1e-4)
        if i > 0:
            dt = traj.times[i] - traj.times[i - 1]
            if dt > 1e-6:
                jerk = np.abs(traj.accelerations[i] - traj.accelerations[i - 1]) / dt
                assert np.all(jerk <= j_max + 0.2)


def test_generate_nonzero_boundary_states() -> None:
    scene = _load_ur5_scene()
    gen = TrajectoryGeneratorRuckig(scene, "arm", RuckigOptions(dt=0.01))

    start = JointConfiguration()
    start.positions = np.zeros(6)
    start.velocities = np.full(6, 0.3)
    start.accelerations = np.full(6, -0.2)

    target = JointConfiguration()
    target.positions = np.full(6, 0.5)
    target.velocities = np.full(6, 0.1)
    target.accelerations = np.zeros(6)

    traj = gen.generate(start, target)
    assert np.allclose(traj.velocities[0], start.velocities, atol=1e-4)
    assert np.allclose(traj.accelerations[0], start.accelerations, atol=1e-4)
    assert np.allclose(traj.positions[-1], target.positions, atol=1e-4)
    assert np.allclose(traj.velocities[-1], target.velocities, atol=1e-4)


def test_online_update_and_retarget() -> None:
    scene = _load_ur5_scene()
    gen = TrajectoryGeneratorRuckig(scene, "arm", RuckigOptions(dt=0.01))

    current = JointConfiguration()
    current.positions = np.zeros(6)
    target_a = JointConfiguration()
    target_a.positions = np.full(6, 0.8)
    target_b = JointConfiguration()
    target_b.positions = np.full(6, -0.4)

    recalcs = 0
    step = None
    for i in range(2000):
        target = target_b if i >= 25 else target_a
        step = gen.update(current, target)
        if step.new_calculation:
            recalcs += 1
        current = step.state
        if i >= 25 and step.status == RuckigStatus.Finished:
            break

    assert step is not None
    assert step.status == RuckigStatus.Finished
    assert recalcs == 2
    assert np.allclose(step.state.positions, target_b.positions, atol=1e-4)


def test_velocity_control_stop() -> None:
    scene = _load_ur5_scene()
    opts = RuckigOptions(
        dt=0.01,
        control_interface=RuckigControlInterface.Velocity,
        synchronization=RuckigSynchronization.Time,
        duration_discretization=RuckigDurationDiscretization.Discrete,
    )
    gen = TrajectoryGeneratorRuckig(scene, "arm", opts)

    start = JointConfiguration()
    start.velocities = np.full(6, 0.7)
    target = JointConfiguration()
    target.velocities = np.zeros(6)

    traj = gen.generate(start, target)
    assert np.allclose(traj.velocities[-1], np.zeros(6), atol=1e-4)
    steps = traj.times[-1] / opts.dt
    assert steps == pytest.approx(round(steps), abs=1e-6)


def test_continuous_joint_shortest_path() -> None:
    scene = _load_kinova_scene()
    gen = TrajectoryGeneratorRuckig(scene, "manipulator", RuckigOptions(dt=0.01))
    nv = gen.getDofs()

    start_collapsed = np.zeros(nv)
    target_collapsed = np.zeros(nv)
    start_collapsed[0] = np.pi - 0.1
    target_collapsed[0] = -np.pi + 0.1

    start = JointConfiguration()
    start.positions = expandContinuousJointPositions(
        scene, "manipulator", start_collapsed
    )
    target = JointConfiguration()
    target.positions = expandContinuousJointPositions(
        scene, "manipulator", target_collapsed
    )

    traj = gen.generate(start, target)
    assert traj.times[-1] < 2.0
    assert np.allclose(
        collapseContinuousJointPositions(scene, "manipulator", traj.positions[-1]),
        collapseContinuousJointPositions(scene, "manipulator", target.positions),
        atol=1e-4,
    )


def test_options_overrides_limits_and_collisions() -> None:
    scene = _load_ur5_scene(load_limits=False)
    gen = TrajectoryGeneratorRuckig(scene, "arm")

    start = JointConfiguration()
    start.positions = np.zeros(6)
    target = JointConfiguration()
    target.positions = np.array([0.4, 0.0, 0.0, 0.0, 0.0, 0.0])

    with pytest.raises(RuntimeError):
        gen.generate(start, target)

    opts = RuckigOptions(
        dt=0.02,
        max_velocity=np.full(6, 1.0),
        max_acceleration=np.full(6, 2.0),
        max_jerk=np.full(6, 10.0),
        check_collisions=True,
    )
    traj = gen.generate(start, target, opts)
    assert len(traj.times) >= 2

    ee_pose = scene.forwardKinematics(
        scene.toFullJointPositions("arm", target.positions), "tool0"
    )
    scene.addBoxGeometry(
        "blocking_box",
        "universe",
        Box(0.5, 0.5, 0.5),
        ee_pose,
        np.array([1.0, 0.0, 0.0, 1.0]),
    )
    with pytest.raises(RuntimeError):
        gen.generate(start, target, opts)

    bad_opts = RuckigOptions(dt=-0.1)
    with pytest.raises(RuntimeError):
        bad_opts.validate()


def test_planar_joint_generate_and_update(tmp_path) -> None:
    urdf = """<robot name="base">
      <link name="world"/>
      <link name="base"/>
      <joint name="base_joint" type="planar">
        <parent link="world"/>
        <child link="base"/>
      </joint>
      <link name="arm"/>
      <joint name="arm_joint" type="revolute">
        <parent link="base"/>
        <child link="arm"/>
        <axis xyz="0 0 1"/>
        <limit lower="-3.14" upper="3.14" effort="1.0" velocity="1.0"/>
      </joint>
    </robot>"""
    limits_yaml = tmp_path / "planar_limits.yaml"
    limits_yaml.write_text(
        """joint_limits:
  base_joint:
    max_velocity: [1.0, 0.8, 1.5]
    max_acceleration: [1.0, 1.0, 2.0]
    max_jerk: [4.0, 4.0, 6.0]
  arm_joint:
    max_acceleration: [2.0]
    max_jerk: [8.0]
"""
    )
    scene = Scene("planar_py_scene", loadUrdfSceneDescriptionFromXml(urdf, []))
    scene.importJointLimitsFromConfig(loadJointLimitsConfig(limits_yaml))

    gen = TrajectoryGeneratorRuckig(scene, "", RuckigOptions(dt=0.01))
    assert gen.getDofs() == 4
    assert len(gen.getJointNames()) == 2

    start = JointConfiguration()
    start.positions = np.array([0.0, 0.0, 1.0, 0.0, 0.0])
    target = JointConfiguration()
    target.positions = np.array([1.2, 0.4, 0.0, 1.0, 0.6])

    traj = gen.generate(start, target)
    assert np.allclose(traj.positions[-1], target.positions, atol=1e-4)

    max_fd_err = 0.0
    for i in range(len(traj.times) - 1):
        dt = traj.times[i + 1] - traj.times[i]
        if dt < 1e-6:
            continue
        fd = scene.difference(traj.positions[i], traj.positions[i + 1]) / dt
        mid = 0.5 * (traj.velocities[i] + traj.velocities[i + 1])
        max_fd_err = max(max_fd_err, float(np.max(np.abs(fd - mid))))
    assert max_fd_err < 1e-2

    current = JointConfiguration()
    current.positions = np.array([0.0, 0.0, 1.0, 0.0, 0.0])
    current.velocities = np.array([0.3, -0.1, 0.2, 0.1])
    current.accelerations = np.zeros(4)
    recalcs = 0
    step = None
    for _ in range(1500):
        step = gen.update(current, target)
        if step.new_calculation:
            recalcs += 1
        current = step.state
        if step.status == RuckigStatus.Finished:
            break

    assert step is not None
    assert step.status == RuckigStatus.Finished
    assert recalcs == 1
    assert np.allclose(step.state.positions, target.positions, atol=1e-4)
