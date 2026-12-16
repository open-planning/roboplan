#!/usr/bin/env python3
"""
Replan a trajectory while it is being executed.

A control loop follows a trajectory between two goals while an obstacle moves through the scene.
Each tick, the rest of the trajectory is checked against the scene as it is now. If it is
blocked, a new trajectory is planned in a background thread on a clone of the scene, from the
state the robot will be in a moment later, velocity included, so the robot switches over without
stopping. If the blockage is too close for that, the robot slows down along its path and plans
again from rest, turning back if the obstacle has come too near.

Planning only knows where the obstacle is now, not where it is going, so the robot can still be
caught by it.
"""

import time
from concurrent.futures import Future, ThreadPoolExecutor

import numpy as np
import pinocchio as pin
import tyro
from common import ObstacleConfig, get_model_data

from roboplan.core import (
    JointConfiguration,
    JointTrajectory,
    PathShortcutter,
    PathShortcuttingOptions,
    Scene,
    SceneContext,
    Sphere,
    hasCollisionsAlongPath,
    loadJointLimitsConfig,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_package_share_dir
from roboplan.rrt import RRT, RRTOptions
from roboplan.toppra import PathParameterizerTOPPRA, SplineFittingMode, TOPPRAOptions

MODEL_NAME = "ur5"
GROUP_NAME = "arm"
GOALS = [
    np.array([-1.2, -1.2, 1.6, -2.0, -np.pi / 2, 0.0]),
    np.array([1.2, -1.2, 1.6, -2.0, -np.pi / 2, 0.0]),
]

OBSTACLE_NAME = "intruder"
OBSTACLE_RADIUS = 0.1
OBSTACLE_PERIOD = 12.0
# Planning keeps this far from where the obstacle is now, since it does not know where it is going.
SAFETY_MARGIN = 0.15

CONTROL_DT = 0.01
SPEED_SCALE = 0.3
COLLISION_CHECK_STEP_SIZE = 0.02
# The trajectory is checked this far ahead, in straight pieces this many samples long.
CHECK_HORIZON = 2.0
CHECK_STRIDE = 5
# How far ahead the robot is when it switches to a new trajectory, which is the planning budget.
HANDOFF_TIME = 0.3
# A blockage closer than this is braked for, and how long braking takes.
BRAKE_HORIZON = 0.5
BRAKE_TIME = 0.3


def obstacle_pose(t: float) -> np.ndarray:
    """The obstacle rises and falls through the space between the two goals."""
    z = 0.6 + 0.3 * np.sin(2.0 * np.pi * t / OBSTACLE_PERIOD)
    return pin.SE3(np.eye(3), np.array([0.5, 0.0, z])).homogeneous


def sample(trajectory: JointTrajectory, t: float) -> tuple[np.ndarray, np.ndarray]:
    """Returns the positions and velocities of a trajectory at a time."""
    index = min(t / CONTROL_DT, len(trajectory.times) - 1.0)
    low = min(int(index), len(trajectory.times) - 2)
    fraction = index - low
    return (
        (1.0 - fraction) * trajectory.positions[low]
        + fraction * trajectory.positions[low + 1],
        (1.0 - fraction) * trajectory.velocities[low]
        + fraction * trajectory.velocities[low + 1],
    )


def time_to_collision(
    scene: Scene, trajectory: JointTrajectory, t: float, q_full: np.ndarray, q_indices
) -> float | None:
    """Returns how long until a trajectory is blocked in the scene as it is now, if it is."""
    context = SceneContext(scene)
    q_start, q_end = q_full.copy(), q_full.copy()
    last = min(int((t + CHECK_HORIZON) / CONTROL_DT), len(trajectory.times) - 1)
    for i in range(int(t / CONTROL_DT), last, CHECK_STRIDE):
        q_start[q_indices] = trajectory.positions[i]
        q_end[q_indices] = trajectory.positions[min(i + CHECK_STRIDE, last)]
        if hasCollisionsAlongPath(context, q_start, q_end, COLLISION_CHECK_STEP_SIZE):
            return max(trajectory.times[i] - t, 0.0)
    return None


def plan(
    scene: Scene,
    q_start: np.ndarray,
    v_start: np.ndarray,
    q_goal: np.ndarray,
    seed: int,
) -> JointTrajectory | None:
    """Plans a trajectory leaving a state at its velocity. Runs on a clone, in its own thread."""
    # The robot cannot turn on the spot, so the path first coasts for twice its stopping distance.
    moving = np.linalg.norm(v_start) > 1.0e-3
    q_coast = q_start
    if moving:
        max_acceleration = (
            SPEED_SCALE * scene.getAccelerationLimitVectors(GROUP_NAME)[1]
        )
        coast = max(
            np.linalg.norm(v_start) * np.max(np.abs(v_start) / max_acceleration), 0.1
        )
        q_coast = q_start + coast * v_start / np.linalg.norm(v_start)
    rrt = RRT(
        scene,
        RRTOptions(
            group_name=GROUP_NAME,
            collision_check_step_size=COLLISION_CHECK_STEP_SIZE,
            max_planning_time=0.8 * HANDOFF_TIME,
            rrt_connect=True,
        ),
    )
    rrt.setRngSeed(seed)
    start, goal = JointConfiguration(), JointConfiguration()
    start.positions, goal.positions = q_coast, q_goal
    try:
        path = rrt.plan(start, goal)
        path = PathShortcutter(
            scene,
            PathShortcuttingOptions(
                group_name=GROUP_NAME,
                max_step_size=COLLISION_CHECK_STEP_SIZE,
                max_iters=30,
            ),
        ).shortcut(path)
        if moving:
            # Evenly spaced waypoints keep the spline from swinging wide after the short coast.
            positions = [q_start]
            for q_a, q_b in zip([q_start, *path.positions[:-1]], path.positions):
                num_steps = int(np.ceil(np.linalg.norm(q_b - q_a) / coast))
                positions += [
                    q_a + (q_b - q_a) * i / num_steps for i in range(1, num_steps + 1)
                ]
            path.positions = positions
        options = TOPPRAOptions(
            dt=CONTROL_DT,
            mode=SplineFittingMode.Cubic,
            velocity_scale=SPEED_SCALE,
            acceleration_scale=SPEED_SCALE,
        )
        return PathParameterizerTOPPRA(scene, GROUP_NAME).generate(
            path, options, None, v_start if moving else None
        )
    except RuntimeError:
        return None


def main(
    duration: float = 40.0,
    rng_seed: int = 1337,
    visualize: bool = True,
    host: str = "localhost",
    port: str = "8000",
):
    """
    Follow trajectories between two goals, replanning around a moving obstacle.

    Parameters:
        duration: How long to run for, in seconds.
        rng_seed: The seed for the planners' random number generators.
        visualize: Whether to show the robot in the ViserVisualizer, in real time.
        host: The host for the ViserVisualizer.
        port: The port for the ViserVisualizer.
    """
    model_data = get_model_data()[MODEL_NAME]
    package_paths = [get_package_share_dir()]
    scene = Scene(
        "online_replanning_scene",
        loadUrdfSceneDescription(model_data.urdf_path, package_paths),
    )
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(model_data.yaml_config_path)
    )
    scene.importSrdf(model_data.srdf_path.read_text())
    ground = ObstacleConfig.box(
        "ground_plane",
        (1.5, 1.5, 0.2),
        (0, 0, -0.1),
        [0.5, 0.5, 0.5, 0.5],
        ["base_link"],
    )
    ground.addToScene(scene)
    # The planning scene has the obstacle with its margin, and this one as it really is.
    true_scene = scene.clone()
    orange = np.array([1.0, 0.5, 0.0, 1.0])
    for a_scene, radius in [
        (scene, OBSTACLE_RADIUS + SAFETY_MARGIN),
        (true_scene, OBSTACLE_RADIUS),
    ]:
        a_scene.addSphereGeometry(
            OBSTACLE_NAME,
            "universe",
            Sphere(radius),
            obstacle_pose(0.0),
            orange,
            ["ground_plane"],
        )

    q_indices = scene.getJointGroupInfo(GROUP_NAME).q_indices
    q_full = scene.getCurrentJointPositions()
    q_full[q_indices] = GOALS[0]
    scene.setJointPositions(q_full)

    viz = None
    if visualize:
        from pinocchio.visualize import ViserVisualizer

        model = pin.buildModelFromUrdf(str(model_data.urdf_path))
        collision_model = pin.buildGeomFromUrdf(
            model,
            str(model_data.urdf_path),
            pin.GeometryType.COLLISION,
            package_dirs=package_paths,
        )
        visual_model = pin.buildGeomFromUrdf(
            model,
            str(model_data.urdf_path),
            pin.GeometryType.VISUAL,
            package_dirs=package_paths,
        )
        ground.addToPinocchioModels(model, collision_model, visual_model)
        viz = ViserVisualizer(model, collision_model, visual_model)
        viz.initViewer(open=True, loadModel=True, host=host, port=port)
        viz.display(q_full)
        marker = viz.viewer.scene.add_icosphere(
            "/intruder", radius=OBSTACLE_RADIUS, color=(255, 128, 0)
        )

    pool = ThreadPoolExecutor(1)
    pending: Future | None = None
    # The time in the current trajectory that the pending one starts at, or -1 if from rest.
    pending_handoff = -1.0

    trajectory: JointTrajectory | None = None
    t_traj = 0.0
    rate = 1.0  # How fast the trajectory is being played back, to slow down along its path.
    escaping = False  # Whether the trajectory was planned from within the margin.
    q, v = GOALS[0].copy(), np.zeros(len(q_indices))
    goal_index = 1
    stats = {
        "goals": 0,
        "moving replans": 0,
        "stops": 0,
        "in margin": 0,
        "collisions": 0,
        "max acceleration": 0.0,
    }
    max_acceleration = scene.getAccelerationLimitVectors(GROUP_NAME)[1]

    for tick in range(int(duration / CONTROL_DT)):
        t = tick * CONTROL_DT
        # The scene only ever knows where the obstacle is now.
        scene.updateGeometryPlacement(OBSTACLE_NAME, "universe", obstacle_pose(t))
        true_scene.updateGeometryPlacement(OBSTACLE_NAME, "universe", obstacle_pose(t))

        # Once the margin reaches the robot, it turns back, avoiding only the obstacle itself.
        in_margin = scene.hasCollisions(q_full)
        check_scene = true_scene if in_margin else scene
        escaping = escaping and in_margin

        ttc = None
        if trajectory is not None:
            ttc = time_to_collision(check_scene, trajectory, t_traj, q_full, q_indices)
            if t_traj >= trajectory.times[-1]:
                trajectory = None
                goal_index = 1 - goal_index
                stats["goals"] += 1

        braking = (ttc is not None and ttc < BRAKE_HORIZON) or (
            in_margin and not escaping
        )
        if braking and rate == 1.0:
            stats["stops"] += 1
        rate = np.clip(
            rate + (-1.0 if braking else 1.0) * CONTROL_DT / BRAKE_TIME, 0.0, 1.0
        )
        stopped = trajectory is None or rate == 0.0

        # Take a finished plan if it still starts where the robot is going to be.
        if pending is not None and pending.done():
            new_trajectory = pending.result()
            usable = new_trajectory is not None and (
                (stopped and pending_handoff < 0.0)
                or (not braking and rate == 1.0 and 0.0 <= t_traj <= pending_handoff)
            )
            if usable and pending_handoff < 0.0:
                trajectory, t_traj, rate = new_trajectory, 0.0, 1.0
                escaping, stopped = in_margin, False
                pending = None
            elif usable and t_traj + CONTROL_DT > pending_handoff:
                trajectory, t_traj = new_trajectory, t_traj - pending_handoff
                stats["moving replans"] += 1
                pending = None
            elif not usable:
                pending = None

        # Plan from rest when stopped, or from a state further along when the path is blocked.
        if pending is None:
            seed = rng_seed + tick
            if stopped:
                if in_margin and trajectory is not None:
                    trajectory, goal_index = None, 1 - goal_index
                pending_handoff = -1.0
                pending = pool.submit(
                    plan,
                    check_scene.clone(),
                    q.copy(),
                    np.zeros_like(v),
                    GOALS[goal_index],
                    seed,
                )
            elif ttc is not None and not braking and rate == 1.0:
                pending_handoff = t_traj + HANDOFF_TIME
                if pending_handoff < min(t_traj + ttc, trajectory.times[-1]):
                    q_handoff, v_handoff = sample(trajectory, pending_handoff)
                    pending = pool.submit(
                        plan,
                        check_scene.clone(),
                        q_handoff,
                        v_handoff,
                        GOALS[goal_index],
                        seed,
                    )

        v_previous = v
        if trajectory is not None:
            t_traj = min(t_traj + rate * CONTROL_DT, trajectory.times[-1])
            q, v = sample(trajectory, t_traj)
            v = rate * v
        q_full[q_indices] = q
        scene.setJointPositions(q_full)
        stats["in margin"] += in_margin
        stats["collisions"] += true_scene.hasCollisions(q_full)
        stats["max acceleration"] = max(
            stats["max acceleration"],
            np.max(np.abs(v - v_previous) / (max_acceleration * CONTROL_DT)),
        )

        if viz is not None:
            marker.position = obstacle_pose(t)[:3, 3]
            viz.display(q_full)
            time.sleep(CONTROL_DT)
        else:
            # Without a clock to keep up with, give the planner the time it would have had.
            while pending is not None and not pending.done():
                time.sleep(1.0e-4)

    pool.shutdown()
    print(
        f"Reached {stats['goals']} goals in {duration:.0f} s, with {stats['moving replans']}"
        f" replans while moving and {stats['stops']} stops."
    )
    print(
        f"Ticks in collision: {stats['collisions']}, and within the safety margin:"
        f" {stats['in margin']}. Largest velocity change between ticks:"
        f" {stats['max acceleration']:.2f} of the acceleration limit."
    )


if __name__ == "__main__":
    tyro.cli(main)
