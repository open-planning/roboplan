"""
Track mock learned policy action chunks.
This example demonstrates how a learned policy action chunk can be treated as a
short-horizon command sequence, interpolated at a smaller control timestep, and
tracked through the OInK solver to respect position and velocity limits (and an optional
acceleration limit).

Supported chunk types:
  1. Cartesian/end-effector targets: sparse absolute SE(3) target poses
  2. Joint-space targets: sparse absolute joint configurations


For multi-arm models such as "dual", Cartesian chunks create one frame task per
end effector, and joint-space chunks visualize trails for all configured end
effectors.
"""

import sys
import time
from typing import Literal

import numpy as np
import pinocchio as pin
import tyro
import xacro
from common import get_home_configuration, get_model_data
from pinocchio.visualize import ViserVisualizer

from roboplan.core import (
    CartesianConfiguration,
    CartesianTrajectory,
    JointConfiguration,
    JointTrajectory,
    Scene,
    loadJointLimitsConfig,
    loadUrdfSceneDescriptionFromXml,
)
from roboplan.example_models import get_package_share_dir
from roboplan.interpolation import (
    interpolateCartesianTrajectory,
    interpolateJointTrajectory,
)
from roboplan.optimal_ik import (
    AccelerationLimit,
    ConfigurationTask,
    ConfigurationTaskOptions,
    FrameTask,
    FrameTaskOptions,
    Oink,
    PositionLimit,
    VelocityLimit,
)
from roboplan.ruckig import (
    RuckigControlInterface,
    RuckigOptions,
    RuckigStatus,
    TrajectoryGeneratorRuckig,
)
from roboplan.visualization import visualizePositionTrace

ActionSpace = Literal["cartesian", "joint"]


def make_mock_cartesian_trajectory(
    scene: Scene,
    q_start: np.ndarray,
    ee_frame_names: list[str],
    horizon: int,
    segment_time: float,
    translation_scale: float = 0.04,
    action_scale: float = 1.0,
) -> CartesianTrajectory:
    """Create a sparse Cartesian target trajectory for all EE frames.

    Args:
        scene: RoboPlan scene used to compute starting end-effector poses.
        q_start: Full starting robot configuration.
        ee_frame_names: End-effector frame names for the trajectory.
        horizon: Number of sparse target poses after the starting pose.
        segment_time: Duration between consecutive sparse Cartesian waypoints, in seconds.
        translation_scale: Per-step translation scale in meters.
        action_scale: Scale applied to the mock Cartesian target paths.

    Returns:
        Sparse Cartesian trajectory containing one transform sequence per EE frame.
    """
    tforms_by_frame = []

    for ee_idx, ee_frame_name in enumerate(ee_frame_names):
        start_pose = scene.forwardKinematics(q_start, ee_frame_name)
        start_rotation = start_pose[:3, :3]
        start_translation = start_pose[:3, 3]

        lateral_offset = (
            0.03 * (ee_idx - 0.5 * (len(ee_frame_names) - 1))
            if len(ee_frame_names) > 1
            else 0.0
        )

        targets = [start_pose.copy()]

        for i in range(horizon):
            phase = (i + 1) / float(horizon)

            local_translation_offset = action_scale * np.array(
                [
                    translation_scale * (i + 1),
                    0.012 * np.sin(np.pi * phase),
                    -0.010 * np.sin(0.5 * np.pi * phase),
                ],
                dtype=float,
            )

            if lateral_offset:
                local_translation_offset += np.array(
                    [0.0, lateral_offset * phase, 0.0],
                    dtype=float,
                )

            target = np.eye(4)
            target[:3, :3] = start_rotation
            target[:3, 3] = (
                start_translation + start_rotation @ local_translation_offset
            )
            targets.append(target)

        tforms_by_frame.append(targets)

    return CartesianTrajectory(
        base_frames=[""] * len(ee_frame_names),
        tip_frames=ee_frame_names,
        times=[idx * segment_time for idx in range(horizon + 1)],
        tforms=tforms_by_frame,
    )


def make_mock_joint_targets(
    scene: Scene,
    q_start: np.ndarray,
    v_indices: np.ndarray,
    num_velocity_variables: int,
    horizon: int,
    joint_delta_scale: float = 0.05,
    action_scale: float = 1.0,
) -> list[np.ndarray]:
    """Create sparse absolute joint-space targets.

    Args:
        scene: RoboPlan scene used to integrate joint offsets.
        q_start: Full starting robot configuration.
        v_indices: Velocity indices for the selected joint group.
        num_velocity_variables: Size of the full robot velocity/tangent vector.
        horizon: Number of sparse target configurations after the start.
        joint_delta_scale: Scale of the joint-space target offsets.
        action_scale: Global scale applied on top of joint_delta_scale.

    Returns:
        Sparse full-configuration joint targets.
    """
    targets = [q_start.copy()]
    delta_full = np.zeros(num_velocity_variables)

    for i in range(horizon):
        phase = (i + 1) / float(horizon)
        direction = np.sin(np.linspace(0.0, np.pi, len(v_indices)) + np.pi * phase)
        delta_full[v_indices] = action_scale * joint_delta_scale * (i + 1) * direction
        targets.append(scene.integrate(q_start, delta_full))

    return targets


def compute_cartesian_trajectory_positions(
    trajectory: CartesianTrajectory,
) -> dict[str, np.ndarray]:
    """Extract xyz positions from a Cartesian trajectory.

    Args:
        trajectory: Cartesian trajectory to extract positions from.

    Returns:
        Dictionary mapping tip frame names to position arrays.
    """
    return {
        tip_frame: np.array([tform[:3, 3].copy() for tform in tforms])
        for tip_frame, tforms in zip(trajectory.tip_frames, trajectory.tforms)
    }


def compute_end_effector_positions(
    scene: Scene,
    configurations: list[np.ndarray],
    ee_frame_names: list[str],
) -> dict[str, np.ndarray]:
    """Compute end-effector xyz positions for multiple frames.

    Args:
        scene: RoboPlan scene used for forward kinematics.
        configurations: Joint configurations to evaluate.
        ee_frame_names: End-effector frame names.

    Returns:
        Dictionary mapping end-effector frame names to position arrays.
    """
    return {
        name: np.array(
            [scene.forwardKinematics(q, name)[:3, 3].copy() for q in configurations]
        )
        for name in ee_frame_names
    }


def visualize_ee_traces(
    viz: ViserVisualizer,
    ee_frame_name: str,
    sparse_pos: np.ndarray,
    dense_pos: np.ndarray,
    executed_pos: np.ndarray,
    executed_color: tuple[int, int, int],
) -> None:
    """Visualize sparse waypoints, dense references, and executed trajectory for one EE.

    Args:
        viz: ViserVisualizer instance.
        ee_frame_name: End-effector frame name used for scene path naming.
        sparse_pos: Sparse policy waypoint positions.
        dense_pos: Dense interpolated target positions.
        executed_pos: Executed end-effector trajectory positions.
        executed_color: RGB color for the executed trajectory trace.
    """
    visualizePositionTrace(
        viz,
        sparse_pos,
        trace_name=f"/action_chunk/{ee_frame_name}/sparse_policy_waypoints/trace",
        waypoint_root=f"/action_chunk/{ee_frame_name}/sparse_policy_waypoints/markers",
        trace_color=(255, 160, 0),
        waypoint_color=(255, 160, 0),
        line_width=1.0,
        waypoint_radius=0.006,
        draw_trace=False,
        draw_waypoints=True,
    )

    visualizePositionTrace(
        viz,
        dense_pos,
        trace_name=f"/action_chunk/{ee_frame_name}/dense_interpolated_targets/trace",
        waypoint_root=f"/action_chunk/{ee_frame_name}/dense_interpolated_targets/markers",
        trace_color=(90, 90, 90),
        waypoint_color=(90, 90, 90),
        line_width=3.0,
        waypoint_radius=0.004,
        draw_trace=True,
        draw_waypoints=True,
        waypoint_stride=10,
    )

    visualizePositionTrace(
        viz,
        executed_pos,
        trace_name=f"/action_chunk/{ee_frame_name}/executed_trace/trace",
        waypoint_root=f"/action_chunk/{ee_frame_name}/executed_trace/markers",
        trace_color=executed_color,
        waypoint_color=executed_color,
        line_width=10.0,
        waypoint_radius=0.01,
        draw_trace=True,
        draw_waypoints=False,
    )


def compute_trajectory_smoothness(
    scene: Scene,
    trajectory: list[np.ndarray],
    dt: float,
) -> dict[str, float]:
    """Compute peak joint velocity, acceleration, and jerk via scene.difference()."""
    if len(trajectory) < 2:
        return {"peak_vel": 0.0, "peak_acc": 0.0, "peak_jerk": 0.0}
    vels = np.array(
        [
            scene.difference(trajectory[i], trajectory[i + 1]) / dt
            for i in range(len(trajectory) - 1)
        ]
    )
    peak_vel = float(np.max(np.abs(vels)))
    peak_acc = 0.0
    peak_jerk = 0.0
    if len(vels) >= 2:
        accs = np.diff(vels, axis=0) / dt
        peak_acc = float(np.max(np.abs(accs)))
        if len(accs) >= 2:
            jerks = np.diff(accs, axis=0) / dt
            peak_jerk = float(np.max(np.abs(jerks)))
    return {"peak_vel": peak_vel, "peak_acc": peak_acc, "peak_jerk": peak_jerk}


def _make_ruckig_config(
    joint_names: list[str],
    positions: np.ndarray,
    num_dofs: int,
) -> JointConfiguration:
    cfg = JointConfiguration()
    cfg.joint_names = joint_names
    cfg.positions = positions.copy()
    cfg.velocities = np.zeros(num_dofs)
    cfg.accelerations = np.zeros(num_dofs)
    return cfg


def rollout_action_chunk(
    scene: Scene,
    joint_group: str,
    model_data,
    model_pin: pin.Model,
    q_start: np.ndarray,
    action_space: ActionSpace,
    chunk_horizon: int,
    action_scale: float,
    segment_time: float,
    control_freq: float,
    task_gain: float,
    lm_damping: float,
    singularity_threshold: float,
    regularization: float,
    limit_acceleration: bool,
    use_ruckig: bool,
    ruckig_accel_scale: float = 1.0,
    ruckig_jerk_scale: float = 1.0,
    step_callback=None,
) -> dict:
    """Roll out a mock policy action chunk using OInK and optional Ruckig smoothing."""
    joint_names = scene.getJointGroupInfo(joint_group).joint_names
    ee_frame_names = model_data.ee_names
    dt = 1.0 / control_freq

    scene.setJointPositions(q_start)
    oink = Oink(scene, joint_group)
    num_variables = len(oink.v_indices)

    v_max = np.hstack(
        [scene.getJointInfo(name).limits.max_velocity for name in joint_names]
    )
    constraints = [
        PositionLimit(oink, gain=1.0),
        VelocityLimit(oink, dt, v_max),
    ]

    if use_ruckig and limit_acceleration:
        print(
            "Warning: both use_ruckig and limit_acceleration were requested; "
            "using Ruckig for acceleration/jerk limits instead of OInK AccelerationLimit."
        )
        limit_acceleration = False

    accel_limit = None
    if limit_acceleration:
        a_max = np.hstack(
            [scene.getJointInfo(name).limits.max_acceleration for name in joint_names]
        )
        accel_limit = AccelerationLimit(oink, dt, a_max)
        constraints.append(accel_limit)
        print(f"Acceleration limit enabled (a_max={a_max}).")

    ruckig = None
    ruckig_state = None
    ruckig_joint_names: list[str] = []
    if use_ruckig:
        ruckig_opts = RuckigOptions(
            dt=dt,
            control_interface=RuckigControlInterface.Position,
            acceleration_scale=ruckig_accel_scale,
            jerk_scale=ruckig_jerk_scale,
        )
        ruckig = TrajectoryGeneratorRuckig(scene, joint_group, ruckig_opts)
        ruckig_joint_names = ruckig.getJointNames()
        ruckig_state = _make_ruckig_config(
            ruckig_joint_names, q_start[oink.q_indices], ruckig.getDofs()
        )
        print(
            f"Ruckig smoothing enabled (accel_scale={ruckig_accel_scale}, "
            f"jerk_scale={ruckig_jerk_scale})."
        )

    dense_cartesian_trajectory = None
    dense_targets: list[np.ndarray] = []
    frame_tasks = []

    if action_space == "cartesian":
        joint_weights = np.full(num_variables, 1e-4)
        config_options = ConfigurationTaskOptions(
            task_gain=0.1, lm_damping=0.0, priority=2
        )
        config_task = ConfigurationTask(
            oink,
            q_start[oink.q_indices],
            joint_weights,
            config_options,
        )

        task_options = FrameTaskOptions(
            position_cost=1.0,
            orientation_cost=0.1,
            task_gain=task_gain,
            lm_damping=lm_damping,
            singularity_threshold=singularity_threshold,
        )
        for ee_frame_name in ee_frame_names:
            goal = CartesianConfiguration()
            goal.base_frame = model_data.base_link
            goal.tip_frame = ee_frame_name
            frame_tasks.append(FrameTask(oink, scene, goal, task_options))

        sparse_cartesian_trajectory = make_mock_cartesian_trajectory(
            scene,
            q_start,
            ee_frame_names,
            chunk_horizon,
            segment_time,
            action_scale=action_scale,
        )
        dense_cartesian_trajectory = interpolateCartesianTrajectory(
            sparse_cartesian_trajectory,
            dt,
        )
        sparse_target_positions_by_frame = compute_cartesian_trajectory_positions(
            sparse_cartesian_trajectory
        )
        dense_target_positions_by_frame = compute_cartesian_trajectory_positions(
            dense_cartesian_trajectory
        )
        tasks = [*frame_tasks, config_task]
    else:
        joint_group_info = scene.getJointGroupInfo(joint_group)
        joint_velocity_indices = np.asarray(joint_group_info.v_indices)
        sparse_targets = make_mock_joint_targets(
            scene,
            q_start,
            joint_velocity_indices,
            model_pin.nv,
            chunk_horizon,
            action_scale=action_scale,
        )
        sparse_trajectory = JointTrajectory()
        sparse_trajectory.times = [
            idx * segment_time for idx in range(len(sparse_targets))
        ]
        sparse_trajectory.positions = sparse_targets
        dense_targets = interpolateJointTrajectory(scene, sparse_trajectory, dt)
        sparse_target_positions_by_frame = compute_end_effector_positions(
            scene, sparse_targets, ee_frame_names
        )
        dense_target_positions_by_frame = compute_end_effector_positions(
            scene, dense_targets, ee_frame_names
        )
        joint_weights = np.ones(num_variables)
        config_options = ConfigurationTaskOptions(
            task_gain=task_gain, lm_damping=lm_damping
        )
        config_task = ConfigurationTask(
            oink,
            q_start[oink.q_indices],
            joint_weights,
            config_options,
        )
        tasks = [config_task]

    scene.setJointPositions(q_start)
    q_current = q_start.copy()
    q_ik = q_start.copy()
    trajectory = [q_current.copy()]
    delta_q = np.zeros(num_variables, dtype=float)
    delta_q_full = np.zeros(model_pin.nv, dtype=float)
    num_steps = (
        len(dense_cartesian_trajectory.times)
        if action_space == "cartesian"
        else len(dense_targets)
    )
    last_target_group = q_start[oink.q_indices].copy()

    for idx in range(num_steps):
        if action_space == "cartesian":
            base_T_world = np.linalg.inv(
                scene.forwardKinematics(q_ik, model_data.base_link)
            )
            for frame_task, frame_tforms in zip(
                frame_tasks, dense_cartesian_trajectory.tforms
            ):
                frame_task.setTargetFrameTransform(base_T_world @ frame_tforms[idx])
            if accel_limit is not None:
                accel_limit.setLastVelocity(delta_q / dt)
            try:
                oink.solveIk(q_ik, tasks, constraints, delta_q, regularization)
            except RuntimeError as exc:
                print(f"Warning: OInK failed at dense step {idx}: {exc}")
                delta_q[:] = 0.0
            delta_q_full[oink.v_indices] = delta_q
            q_ik = scene.integrate(q_ik, delta_q_full)
            last_target_group = q_ik[oink.q_indices].copy()
        else:
            target_group = dense_targets[idx][oink.q_indices]
            last_target_group = target_group.copy()
            if ruckig is None:
                config_task.setTargetConfiguration(target_group)
                if accel_limit is not None:
                    accel_limit.setLastVelocity(delta_q / dt)
                try:
                    oink.solveIk(q_ik, tasks, constraints, delta_q, regularization)
                except RuntimeError as exc:
                    print(f"Warning: OInK failed at dense step {idx}: {exc}")
                    delta_q[:] = 0.0
                delta_q_full[oink.v_indices] = delta_q
                q_ik = scene.integrate(q_ik, delta_q_full)

        if ruckig is not None and ruckig_state is not None:
            tgt_cfg = _make_ruckig_config(
                ruckig_joint_names, last_target_group, ruckig.getDofs()
            )
            step = ruckig.update(ruckig_state, tgt_cfg)
            ruckig_state = step.state
            q_current = q_current.copy()
            q_current[oink.q_indices] = step.state.positions
        else:
            q_current = q_ik.copy()

        scene.setJointPositions(q_current)
        trajectory.append(q_current.copy())
        if step_callback is not None:
            step_callback(q_current)

    # Settle to the final chunk target when Ruckig is enabled.
    if ruckig is not None and ruckig_state is not None:
        tgt_cfg = _make_ruckig_config(
            ruckig_joint_names, last_target_group, ruckig.getDofs()
        )
        max_settle_steps = max(1, int(2.0 / dt))
        for _ in range(max_settle_steps):
            step = ruckig.update(ruckig_state, tgt_cfg)
            ruckig_state = step.state
            q_current = q_current.copy()
            q_current[oink.q_indices] = step.state.positions
            scene.setJointPositions(q_current)
            trajectory.append(q_current.copy())
            if step_callback is not None:
                step_callback(q_current)
            if step.status == RuckigStatus.Finished:
                break

    executed_ee_positions_by_frame = compute_end_effector_positions(
        scene,
        trajectory,
        ee_frame_names,
    )
    final_ee_errors = {
        ee: float(
            np.linalg.norm(
                executed_ee_positions_by_frame[ee][-1]
                - sparse_target_positions_by_frame[ee][-1]
            )
        )
        for ee in ee_frame_names
    }
    smoothness = compute_trajectory_smoothness(scene, trajectory, dt)

    return {
        "trajectory": trajectory,
        "sparse_target_positions_by_frame": sparse_target_positions_by_frame,
        "dense_target_positions_by_frame": dense_target_positions_by_frame,
        "executed_ee_positions_by_frame": executed_ee_positions_by_frame,
        "final_ee_errors": final_ee_errors,
        "smoothness": smoothness,
    }


def main(
    model: str = "ur5",
    action_space: ActionSpace = "cartesian",
    chunk_horizon: int = 6,
    action_scale: float = 1.0,
    segment_time: float = 0.5,
    control_freq: float = 100.0,
    task_gain: float = 1.0,
    lm_damping: float = 1.0,
    singularity_threshold: float = 0.1,
    regularization: float = 1e-6,
    limit_acceleration: bool = False,
    use_ruckig: bool = False,
    ruckig_accel_scale: float = 1.0,
    ruckig_jerk_scale: float = 1.0,
    sleep: bool = False,
    playback_speed: float = 1.0,
    host: str = "localhost",
    port: str = "8000",
):
    """Track a mock policy action chunk.

    Args:
        model: Robot model name from roboplan_examples/python/common.py.
        action_space: Whether to use Cartesian or joint-space mock action chunks.
        chunk_horizon: Number of sparse targets in the mock policy-like chunk.
        action_scale: Scale applied to the mock target chunk to make the motion shorter or longer.
        segment_time: Duration between consecutive sparse action waypoints, in seconds.
        control_freq: Dense interpolation/tracking frequency, in Hz.
        task_gain: OInK task gain (FrameTask in Cartesian mode, ConfigurationTask in joint mode).
        lm_damping: OInK task Levenberg-Marquardt damping.
        singularity_threshold: Damps near-singular directions of the frame task (0 disables).
            Higher values stop the arm more smoothly there but can add lag in some directions.
        regularization: Tikhonov regularization passed to OInK.
        limit_acceleration: If true (and the model defines acceleration limits), add an OInK
            AccelerationLimit so the executed motion respects joint acceleration limits.
        use_ruckig: If true, smooth executed joint commands through TrajectoryGeneratorRuckig
            for jerk-limited motion (replaces OInK AccelerationLimit).
        ruckig_accel_scale: Acceleration limit scale factor in (0, 1] when use_ruckig is true.
        ruckig_jerk_scale: Jerk limit scale factor in (0, 1] when use_ruckig is true.
        sleep: If true, sleep between dense tracking steps while generating the trajectory.
        playback_speed: Playback speed multiplier for GUI animation.
        host: Viser host.
        port: Viser port.
    """
    model_data = get_model_data().get(model)
    if model_data is None:
        print(f"Invalid model requested: {model}")
        print(f"Available models: {list(get_model_data().keys())}")
        sys.exit(1)

    if control_freq <= 0.0:
        raise ValueError("control_freq must be positive.")
    if segment_time <= 0.0:
        raise ValueError("segment_time must be positive.")
    if playback_speed <= 0.0:
        raise ValueError("playback_speed must be positive.")

    package_paths = [get_package_share_dir()]

    urdf_xml = xacro.process_file(model_data.urdf_path).toxml()
    srdf_xml = xacro.process_file(model_data.srdf_path).toxml()

    scene = Scene(
        "policy_action_chunk_scene",
        loadUrdfSceneDescriptionFromXml(urdf_xml, package_paths),
    )
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(model_data.yaml_config_path)
    )
    scene.importSrdf(srdf_xml)

    joint_group = model_data.default_joint_group
    joint_names = scene.getJointGroupInfo(joint_group).joint_names

    print(f"\n=== Model: {model} ===")
    print(f"Joint group: {joint_group}")
    print(f"Joint names: {joint_names}")
    print(f"Action space: {action_space}")
    print(f"Action scale: {action_scale}")

    # Separate Pinocchio model (with mimic joints) for visualization.
    model_pin = pin.buildModelFromXML(urdf_xml, mimic=True)
    q_start = get_home_configuration(scene, model_data)

    collision_model = pin.buildGeomFromUrdfString(
        model_pin,
        urdf_xml,
        pin.GeometryType.COLLISION,
        package_dirs=package_paths,
    )
    visual_model = pin.buildGeomFromUrdfString(
        model_pin,
        urdf_xml,
        pin.GeometryType.VISUAL,
        package_dirs=package_paths,
    )

    viz = ViserVisualizer(model_pin, collision_model, visual_model)
    viz.initViewer(open=True, loadModel=True, host=host, port=port)
    viz.display(q_start)

    scene.setJointPositions(q_start)

    dt = 1.0 / control_freq
    animation_dt = dt / playback_speed

    print(f"Dense control dt: {dt:.4f} s")
    print(f"Sparse segment time: {segment_time:.4f} s")
    print(
        f"Interpolation intervals per segment: {max(1, int(np.ceil(segment_time / dt)))}"
    )

    ee_frame_names = model_data.ee_names
    if not ee_frame_names:
        raise ValueError(f"Model '{model}' has no configured end-effectors.")
    print(f"End-effectors: {ee_frame_names}")

    def _step_viz(q_cur: np.ndarray) -> None:
        if sleep:
            viz.display(q_cur)
            time.sleep(dt)

    rollout = rollout_action_chunk(
        scene=scene,
        joint_group=joint_group,
        model_data=model_data,
        model_pin=model_pin,
        q_start=q_start,
        action_space=action_space,
        chunk_horizon=chunk_horizon,
        action_scale=action_scale,
        segment_time=segment_time,
        control_freq=control_freq,
        task_gain=task_gain,
        lm_damping=lm_damping,
        singularity_threshold=singularity_threshold,
        regularization=regularization,
        limit_acceleration=limit_acceleration,
        use_ruckig=use_ruckig,
        ruckig_accel_scale=ruckig_accel_scale,
        ruckig_jerk_scale=ruckig_jerk_scale,
        step_callback=_step_viz if sleep else None,
    )
    trajectory = rollout["trajectory"]
    sparse_target_positions_by_frame = rollout["sparse_target_positions_by_frame"]
    dense_target_positions_by_frame = rollout["dense_target_positions_by_frame"]
    executed_ee_positions_by_frame = rollout["executed_ee_positions_by_frame"]
    smooth = rollout["smoothness"]

    print(f"Sparse targets: {len(sparse_target_positions_by_frame[ee_frame_names[0]])}")
    print(f"Dense targets:  {len(dense_target_positions_by_frame[ee_frame_names[0]])}")
    print("Finished tracking action chunk.")
    print(f"Generated trajectory with {len(trajectory)} configurations.")
    print(
        f"Smoothness: peak_vel={smooth['peak_vel']:.3f} rad/s, "
        f"peak_acc={smooth['peak_acc']:.3f} rad/s^2, "
        f"peak_jerk={smooth['peak_jerk']:.3f} rad/s^3"
    )
    for ee, err in rollout["final_ee_errors"].items():
        print(f"Final EE error ({ee}): {err:.4f} m")

    trace_colors = [
        (0, 80, 255),
        (0, 180, 120),
        (180, 0, 255),
        (255, 80, 80),
    ]

    current_ee_markers = {}

    for ee_idx, ee_frame_name in enumerate(ee_frame_names):
        executed_color = trace_colors[ee_idx % len(trace_colors)]

        # Visualize 1. sparse policy waypoints,
        # 2. dense interpolated references,
        # 3. final executed trajectory
        visualize_ee_traces(
            viz,
            ee_frame_name,
            sparse_target_positions_by_frame[ee_frame_name],
            dense_target_positions_by_frame[ee_frame_name],
            executed_ee_positions_by_frame[ee_frame_name],
            executed_color,
        )

        current_ee_markers[ee_frame_name] = viz.viewer.scene.add_icosphere(
            f"/action_chunk/{ee_frame_name}/current_ee",
            radius=0.022,
            position=executed_ee_positions_by_frame[ee_frame_name][0],
            color=(255, 0, 0),
        )

    print("Visualization added:")
    print("  orange: sparse policy waypoints shown as small markers only")
    print("  gray:   dense interpolated targets")
    if action_space == "cartesian":
        print("  colored traces: executed OInK-constrained end-effector trajectories")
    else:
        print("  colored traces: executed OInK-constrained joint-space trajectories")
    print("  red spheres: current end-effector positions")
    print("Use the Viser GUI controls to animate, scrub, or reset the trajectory.")

    animating = False

    animate_button = viz.viewer.gui.add_button("Animate action chunk")
    reset_button = viz.viewer.gui.add_button("Reset")
    step_slider = viz.viewer.gui.add_slider(
        "Trajectory step",
        min=0,
        max=len(trajectory) - 1,
        step=1,
        initial_value=0,
    )

    def display_step(target_step_idx: int, update_slider: bool = True):
        """Display one tracked configuration by index."""
        target_step_idx = max(0, min(target_step_idx, len(trajectory) - 1))
        viz.display(trajectory[target_step_idx])
        for ee_frame_name, marker in current_ee_markers.items():
            marker.position = executed_ee_positions_by_frame[ee_frame_name][
                target_step_idx
            ]
        if update_slider:
            step_slider.value = target_step_idx

    @animate_button.on_click
    def animate_action_chunk(_):
        nonlocal animating
        if animating:
            return

        animating = True
        animate_button.disabled = True
        step_slider.disabled = True
        reset_button.disabled = True

        start_step_idx = int(step_slider.value)
        if start_step_idx >= len(trajectory) - 1:
            start_step_idx = 0

        for idx in range(start_step_idx, len(trajectory)):
            display_step(idx)
            time.sleep(animation_dt)

        animating = False
        animate_button.disabled = False
        step_slider.disabled = False
        reset_button.disabled = False

    @step_slider.on_update
    def update_step_from_slider(_):
        if animating:
            return
        display_step(int(step_slider.value), update_slider=False)

    @reset_button.on_click
    def reset(_):
        if animating:
            return
        display_step(0)

    try:
        while True:
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    tyro.cli(main)
