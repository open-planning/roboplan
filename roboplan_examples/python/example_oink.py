#!/usr/bin/env python3

import sys
import threading
import time

import numpy as np
import pinocchio as pin
import tyro
import xacro
from common import get_model_data
from pinocchio.visualize import ViserVisualizer

from roboplan.core import (
    CartesianConfiguration,
    Scene,
    loadJointLimitsConfig,
    loadUrdfSceneDescriptionFromXml,
)
from roboplan.example_models import get_package_share_dir
from roboplan.filters import SE3LowPassFilter
from roboplan.optimal_ik import (
    AccelerationLimit,
    ConfigurationTask,
    ConfigurationTaskOptions,
    FrameTask,
    FrameTaskOptions,
    FrameVelocityLimit,
    Oink,
    PositionLimit,
    SelfCollisionBarrier,
    SelfCollisionBarrierOptions,
    VelocityLimit,
)


def main(
    model: str = "ur5",
    task_gain: float = 1.0,
    lm_damping: float = 1.0,
    singularity_threshold: float = 0.1,
    regularization: float = 1e-3,
    control_freq: float = 100.0,
    reference_filter_tau: float = 0.1,
    self_collision_num_pairs: int = 0,
    self_collision_d_min: float = 0.02,
    self_collision_d_max: float = 0.25,
    self_collision_gain: float = 1.0,
    limit_acceleration: bool = False,
    max_tool_linear_speed: float = 0.0,
    host: str = "localhost",
    port: str = "8000",
):
    """
    Run the optimal IK example.

    Parameters:
        model: The name of the model to use.
        task_gain: Task gain (alpha) for the IK solver (0-1).
        lm_damping: Levenberg-Marquardt damping for regularization.
        singularity_threshold: Damps near-singular directions of the frame task (0 disables).
            Higher values stop the arm more smoothly there but can add lag in some directions.
        regularization: Tikhonov regularization weight for the QP Hessian. Higher values
            improve numerical stability but may reduce task tracking accuracy.
        control_freq: Control loop frequency in Hz.
        reference_filter_tau: Time constant for reference filtering in seconds. Smooths
            target pose changes to prevent sudden jumps. Set to 0 to disable filtering.
        self_collision_num_pairs: Number of closest collision pairs constrained by the
            self-collision barrier; 0 disables the barrier. Can significantly increase solve
            time, especially for models with high-resolution collision meshes.
        self_collision_d_min: Minimum distance (meters) the IK solver will try to keep
            between every pair of self-collision bodies declared by the SRDF.
        self_collision_d_max: Distance (meters) beyond which pairs skip exact distance checks
            (broadphase culling). Speeds up checking by pruning far-away, complex meshes.
        self_collision_gain: Barrier gain (gamma) for the self-collision barrier. Higher
            values produce stronger pushback as bodies approach `self_collision_d_min`.
        limit_acceleration: If true, adds an acceleration limit. The control loop also feeds
            it a target displacement each step, so the arm brakes into the marker instead of
            overshooting.
        max_tool_linear_speed: If positive, adds a FrameVelocityLimit that caps the linear
            speed of each end effector at this value (m/s, per axis), on top of the joint
            velocity limits. 0 disables it.
        host: The host for the ViserVisualizer.
        port: The port for the ViserVisualizer.
    """
    model_data = get_model_data().get(model)
    if model_data is None:
        print(f"Invalid model requested: {model}")
        sys.exit(1)

    package_paths = [get_package_share_dir()]

    # Pre-process with xacro. This is not necessary for raw URDFs.
    urdf_xml = xacro.process_file(model_data.urdf_path).toxml()
    srdf_xml = xacro.process_file(model_data.srdf_path).toxml()

    scene = Scene(
        "oink_scene",
        loadUrdfSceneDescriptionFromXml(urdf_xml, package_paths),
    )
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(model_data.yaml_config_path)
    )
    scene.importSrdf(srdf_xml)

    print(f"\n=== Model: {model} ===")
    joint_names = scene.getJointGroupInfo(model_data.default_joint_group).joint_names
    print(
        f"Number of joints in group '{model_data.default_joint_group}': {len(joint_names)}"
    )
    print("Joint names:")
    for i, name in enumerate(joint_names):
        print(f"  {i}: {name}")
    print()

    q_full = scene.getCurrentJointPositions()

    # Build a separate Pinocchio model (with mimic joints) for visualization. Until Pinocchio
    # and Coal have nanobind bindings, it cannot be taken from the scene.
    model_pin = pin.buildModelFromXML(urdf_xml, mimic=True)
    collision_model = pin.buildGeomFromUrdfString(
        model_pin, urdf_xml, pin.GeometryType.COLLISION, package_dirs=package_paths
    )
    visual_model = pin.buildGeomFromUrdfString(
        model_pin, urdf_xml, pin.GeometryType.VISUAL, package_dirs=package_paths
    )

    viz = ViserVisualizer(model_pin, collision_model, visual_model)
    viz.initViewer(open=True, loadModel=True, host=host, port=port)

    # Set up the Oink solver
    oink = Oink(scene, model_data.default_joint_group)
    num_variables = len(oink.v_indices)
    print(f"\nConfiguration space dimension (nq): {len(q_full)}")
    print(f"Velocity space dimension (nv): {num_variables}")

    # Guards scene access between the control thread and the Viser callbacks.
    scene_lock = threading.Lock()

    dt = 1.0 / control_freq

    # Create constraints
    position_limit = PositionLimit(oink, gain=1.0)

    v_max = np.hstack(
        [scene.getJointInfo(name).limits.max_velocity for name in joint_names]
    )
    velocity_limit = VelocityLimit(oink, dt, v_max)

    constraints = [position_limit, velocity_limit]

    if limit_acceleration:
        a_max = np.hstack(
            [scene.getJointInfo(name).limits.max_acceleration for name in joint_names]
        )
        accel_limit = AccelerationLimit(oink, dt, a_max)
        constraints.append(accel_limit)

    # Optional Cartesian speed limit on each end effector. It holds together with the joint
    # velocity limits above, so the arm slows down whenever either would be exceeded. Rotation
    # is left free.
    if max_tool_linear_speed > 0:
        v_max_tool = np.hstack([np.full(3, max_tool_linear_speed), np.full(3, np.inf)])
        for name in model_data.ee_names:
            constraints.append(FrameVelocityLimit(oink, scene, name, dt, v_max_tool))

    # Self-collision barrier: keep every collision pair in the model at least
    # `self_collision_d_min` meters apart. Skip when the model has no collision pairs.
    if self_collision_num_pairs > 0:
        print(
            f"Self-collision barrier enabled with {self_collision_num_pairs} collision pair(s)."
        )
        self_collision_barrier = SelfCollisionBarrier(
            oink,
            scene,
            dt=dt,
            options=SelfCollisionBarrierOptions(
                n_collision_pairs=self_collision_num_pairs,
                gain=self_collision_gain,
                safe_displacement_gain=0.01,
                d_min=self_collision_d_min,
                d_max=self_collision_d_max,
            ),
        )
        barriers = [self_collision_barrier]
    else:
        barriers = []

    # Validate starting joint configuration size (should match nq)
    q_canonical = np.array(model_data.starting_joint_config)
    if len(q_canonical) != len(q_full):
        print(
            f"\nWarning: starting_joint_config size ({len(q_canonical)}) doesn't match "
            f"configuration space dimension ({len(q_full)}), using current scene positions instead"
        )
        with scene_lock:
            q_canonical = scene.getCurrentJointPositions()
    print(
        f"\nUsing starting pose for '{model}' (configuration space size: {len(q_canonical)})"
    )
    print(f"  {q_canonical}")

    # Regularize toward the starting pose with a ConfigurationTask at priority 2. It is projected
    # into the nullspace of the (priority 1) FrameTask, so it only uses the redundant degrees of
    # freedom the FrameTask leaves free and never sacrifices end-effector tracking.
    joint_weights = np.full(num_variables, 0.05)
    config_options = ConfigurationTaskOptions(task_gain=0.1, lm_damping=0.0, priority=2)
    config_task = ConfigurationTask(
        oink, q_canonical[oink.q_indices], joint_weights, config_options
    )

    task_options = FrameTaskOptions(
        position_cost=1.0,
        orientation_cost=0.1,
        task_gain=task_gain,
        lm_damping=lm_damping,
        singularity_threshold=singularity_threshold,
    )

    # One FrameTask and interactive marker per end effector.
    frame_tasks = []
    transform_controls = []
    for name in model_data.ee_names:
        goal = CartesianConfiguration()
        goal.base_frame = model_data.base_link
        goal.tip_frame = name

        frame_task = FrameTask(oink, scene, goal, task_options)
        frame_tasks.append(frame_task)

        controls = viz.viewer.scene.add_transform_controls(
            "/ik_marker/" + name,
            depth_test=False,
            scale=0.2,
            disable_sliders=True,
            visible=True,
        )
        transform_controls.append(controls)

    # Low-pass filters smooth sudden changes in the target pose.
    reference_filters = []
    raw_targets = []  # Store unfiltered targets from user input
    for name in model_data.ee_names:
        initial_pose = scene.forwardKinematics(q_full, name)
        ref_filter = SE3LowPassFilter(tau=reference_filter_tau)
        ref_filter.reset(initial_pose)
        reference_filters.append(ref_filter)
        raw_targets.append(initial_pose.copy())

    def update_goals(_):
        global paused
        with scene_lock:
            for idx, controls in enumerate(transform_controls):
                tform = pin.SE3(
                    pin.Quaternion(controls.wxyz[[1, 2, 3, 0]]), controls.position
                ).homogeneous
                raw_targets[idx] = tform.copy()
        paused = False

    for controls in transform_controls:
        controls.on_update(update_goals)

    tasks = frame_tasks + [config_task]

    # Control loop
    running = True
    global paused
    paused = True  # Start paused until user moves marker

    def control_loop():
        delta_q = np.zeros(num_variables)
        delta_q_target = np.zeros(num_variables)
        delta_q_full = np.zeros(model_pin.nv)
        # Visualization is throttled and runs outside the scene lock so the Viser push to
        # the browser cannot stretch the control period. The solver assumes a fixed dt, so
        # keeping the control loop at a steady rate prevents jitter.
        display_period = max(dt, 1.0 / 30.0)
        last_display = 0.0
        while running:
            loop_start = time.time()
            q_to_display = None

            if not paused:
                with scene_lock:
                    q_current = scene.getCurrentJointPositions()

                    # Marker targets are in the world frame, but each FrameTask expects its
                    # target expressed in the task's base frame. Convert using the base
                    # frame's current world pose (identity when base_frame is "universe").
                    base_T_world = np.linalg.inv(
                        scene.forwardKinematics(q_current, model_data.base_link)
                    )

                    # Filter the raw targets, unless filtering is disabled (tau = 0).
                    if reference_filter_tau > 0:
                        for idx, ref_filter in enumerate(reference_filters):
                            filtered_target = ref_filter.update(raw_targets[idx], dt)
                            frame_tasks[idx].setTargetFrameTransform(
                                base_T_world @ filtered_target
                            )
                    else:
                        for idx in range(len(frame_tasks)):
                            frame_tasks[idx].setTargetFrameTransform(
                                base_T_world @ raw_targets[idx]
                            )

                    if limit_acceleration:
                        # Center the acceleration bound on the previous step's velocity
                        # (delta_q / dt) so the limit couples consecutive control steps.
                        accel_limit.setLastVelocity(delta_q / dt)

                        # Solve the tasks alone for the target delta_q, so the acceleration
                        # limit can brake toward the target instead of overshooting it.
                        oink.solveIk(scene, tasks, delta_q_target, regularization)
                        accel_limit.setTargetDisplacement(delta_q_target)

                    # Solve IK for one step with constraints (and the self-collision
                    # barrier when the model has collision pairs).
                    try:
                        oink.solveIk(
                            q_current,
                            tasks,
                            constraints,
                            barriers,
                            delta_q,
                            regularization,
                        )
                    except RuntimeError as e:
                        delta_q = np.zeros(num_variables)
                        print(f"Warning: IK solver failed: {e}, using zero delta_q")

                    # Integrate: delta_q is a displacement (already limited by VelocityLimit)
                    delta_q_full[oink.v_indices] = delta_q

                    q_current = scene.integrate(q_current, delta_q_full)

                    # Update the scene state after applying velocities. The solver reads
                    # its own context, posed from the q passed to solveIk, so there is no
                    # forward kinematics to prime here for the next iteration.
                    scene.setJointPositions(q_current)

                    q_to_display = q_current
            else:
                # While paused (including just after a reset), hold the filter and
                # last-velocity state at rest so resuming starts from zero velocity
                # rather than replaying a stale displacement.
                delta_q[:] = 0.0
                delta_q_full[:] = 0.0

            if (
                q_to_display is not None
                and (loop_start - last_display) >= display_period
            ):
                viz.display(q_to_display)
                last_display = loop_start

            elapsed = time.time() - loop_start
            time.sleep(max(0, dt - elapsed))

    control_thread = threading.Thread(target=control_loop, daemon=True)
    control_thread.start()

    reset_button = viz.viewer.gui.add_button("Reset Marker")

    @reset_button.on_click
    def reset_position(_):
        global paused
        paused = True
        with scene_lock:
            q_current = scene.getCurrentJointPositions()
            for idx, controls in enumerate(transform_controls):
                fk_tform = scene.forwardKinematics(
                    q_current, frame_tasks[idx].frame_name
                )
                controls.position = fk_tform[:3, 3]
                controls.wxyz = pin.Quaternion(fk_tform[:3, :3]).coeffs()[[3, 0, 1, 2]]
                # Reset raw target and filter state to current pose
                raw_targets[idx] = fk_tform.copy()
                if reference_filter_tau > 0:
                    reference_filters[idx].reset(fk_tform)
        viz.display(q_current)

    random_button = viz.viewer.gui.add_button("Randomize Pose")

    @random_button.on_click
    def randomize_position(_):
        global paused
        paused = True
        with scene_lock:
            q_rand = scene.randomCollisionFreePositions()
            scene.setJointPositions(q_rand)
        reset_position(_)

    # Display the arm and marker at the starting position
    q_full = q_canonical.copy()
    with scene_lock:
        scene.setJointPositions(q_full)

        # Initialize raw targets and filters to current EE poses
        for idx, name in enumerate(model_data.ee_names):
            initial_pose = scene.forwardKinematics(q_full, name)
            raw_targets[idx] = initial_pose.copy()
            if reference_filter_tau > 0:
                reference_filters[idx].reset(initial_pose)

    viz.display(q_full)
    reset_position(None)

    # Sleep forever, control loop runs in background thread
    try:
        while True:
            time.sleep(10.0)
    except KeyboardInterrupt:
        running = False
        control_thread.join(timeout=1.0)


if __name__ == "__main__":
    tyro.cli(main)
