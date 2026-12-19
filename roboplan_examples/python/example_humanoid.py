#!/usr/bin/env python3
"""
Whole-body planning for a humanoid with a floating base.

The Unitree G1 reaches with its left hand around a bar while standing: whole-body IK finds the
reaching posture, then RRT-Connect plans across all 35 degrees of freedom, base included. Both
keep the feet where they are and the center of mass over them.
"""

import tempfile
import time

import numpy as np
import pinocchio as pin
import tyro
import yaml

from roboplan.core import (
    Box,
    CartesianConfiguration,
    CenterOfMassConstraint,
    ConstraintProjector,
    ConstraintProjectorOptions,
    JointConfiguration,
    PathShortcutter,
    PathShortcuttingOptions,
    PoseConstraint,
    Scene,
    hasCollisionsAlongPath,
    loadJointLimitsConfig,
    loadMjcfModel,
)
from roboplan.example_models import get_package_models_dir
from roboplan.optimal_ik import (
    CenterOfMassTask,
    CenterOfMassTaskOptions,
    ConfigurationTask,
    ConfigurationTaskOptions,
    FrameTask,
    FrameTaskOptions,
    IterativeSolveOptions,
    Oink,
    PositionLimit,
)
from roboplan.rrt import RRT, RRTOptions
from roboplan.toppra import PathParameterizerTOPPRA, SplineFittingMode, TOPPRAOptions
from roboplan.visualization import visualizeJointTrajectory

MJCF_PATH = str(get_package_models_dir() / "unitree_g1_robot_model" / "g1.xml")
BASE_JOINT = "floating_base_joint"
FEET = ["left_ankle_roll_link", "right_ankle_roll_link"]
HAND = "left_wrist_yaw_link"
TORSO = "torso_link"
STANDING_HEIGHT = 0.79
# The robot starts with its knees bent, and a cap on the base height keeps them bent.
KNEE_BEND = 0.4
MAX_BASE_HEIGHT = 0.75

# Where the hand reaches to, relative to where it starts.
REACH = np.array([0.25, 0.1, -0.25])
REACH_VARIATION = np.array([0.05, 0.1, 0.1])
BAR_SIZE = (0.03, 0.4, 0.03)
BAR_XYZ = (0.3, 0.2, 0.74)

# How far the center of mass may stray from the middle of the feet, in x and y.
COM_MARGIN = np.array([0.05, 0.08])

# How far the torso, which carries the head, may roll and pitch, in radians.
TORSO_TILT = 0.7

# The MJCF has no velocity or acceleration limits. The base's are [linear, angular].
MAX_VELOCITY, MAX_ACCELERATION = 2.0, 4.0
MAX_BASE_VELOCITY = [0.5, 0.5, 0.5, 1.0, 1.0, 1.0]
MAX_BASE_ACCELERATION = [1.0, 1.0, 1.0, 2.0, 2.0, 2.0]


def main(
    max_planning_time: float = 20.0,
    rng_seed: int = 1337,
    visualize: bool = True,
    host: str = "localhost",
    port: str = "8000",
):
    """
    Plan a whole-body reach for the Unitree G1, with its feet planted and its balance kept.

    Parameters:
        max_planning_time: The maximum time (in seconds) for the RRT search.
        rng_seed: The seed for the planner's random number generator.
        visualize: Whether to play the trajectory back in the ViserVisualizer.
        host: The host for the ViserVisualizer.
        port: The port for the ViserVisualizer.
    """
    scene = Scene("humanoid_scene", loadMjcfModel(MJCF_PATH))
    scene.allowAdjacentLinkCollisions()
    # The hip roll links overlap the pelvis when the hips flex.
    for side in ("left", "right"):
        scene.setCollisions("pelvis", f"{side}_hip_roll_link", False)
    limits = {
        name: {"max_velocity": [MAX_VELOCITY], "max_acceleration": [MAX_ACCELERATION]}
        for name in scene.getJointNames()
    }
    limits[BASE_JOINT] = {
        "max_position": [1.0, 1.0, MAX_BASE_HEIGHT, np.inf, np.inf, np.inf],
        "max_velocity": MAX_BASE_VELOCITY,
        "max_acceleration": MAX_BASE_ACCELERATION,
    }
    with tempfile.NamedTemporaryFile("w", suffix=".yaml") as config_file:
        yaml.safe_dump({"joint_limits": limits}, config_file)
        config_file.flush()
        scene.importJointLimitsFromConfig(loadJointLimitsConfig(config_file.name))

    # The configuration is [base position, base quaternion, joints].
    q_start = scene.getCurrentJointPositions()
    q_start[2] = STANDING_HEIGHT
    # Start with the knees slightly bent, lowering the base to keep the feet on the ground.
    foot_height = scene.forwardKinematics(q_start, FEET[0])[2, 3]
    legs = [
        f"{side}_{joint}_joint"
        for side in ("left", "right")
        for joint in ("hip_pitch", "knee", "ankle_pitch")
    ]
    q_start[scene.getJointPositionIndices(legs)] = KNEE_BEND * np.array([-1, 2, -1] * 2)
    q_start[2] -= scene.forwardKinematics(q_start, FEET[0])[2, 3] - foot_height
    scene.setJointPositions(q_start)

    bar_tform = np.eye(4)
    bar_tform[:3, 3] = BAR_XYZ
    scene.addBoxGeometry(
        "bar", "universe", Box(*BAR_SIZE), bar_tform, np.array([0.8, 0.4, 0.2, 1.0])
    )

    feet_tforms = [scene.forwardKinematics(q_start, foot) for foot in FEET]
    feet_middle = np.mean([tform[:2, 3] for tform in feet_tforms], axis=0)
    hand_start = scene.forwardKinematics(q_start, HAND)
    torso_tform = scene.forwardKinematics(q_start, TORSO)

    # Whole-body IK: the feet and the center of mass come first, then the hand, then posture.
    oink = Oink(scene, "")
    tasks = [
        FrameTask(
            oink, scene, CartesianConfiguration("", foot, tform), FrameTaskOptions()
        )
        for foot, tform in zip(FEET, feet_tforms)
    ]
    tasks.append(
        CenterOfMassTask(
            oink,
            np.array([*feet_middle, 0.0]),
            CenterOfMassTaskOptions(cost=np.array([1.0, 1.0, 0.0]), tolerance=0.01),
        )
    )
    posture_weights = np.full(scene.getJointGroupInfo("").v_indices.size, 1.0e-3)
    posture_weights[:6] = 0.0
    posture = ConfigurationTask(
        oink,
        q_start,
        posture_weights,
        ConfigurationTaskOptions(priority=2, task_gain=0.1),
    )
    ik_options = IterativeSolveOptions()
    ik_options.max_iters = 300
    ik_options.max_time = 1.0
    ik_options.check_collisions = True

    # Planning holds the same things as constraints that every configuration is projected onto.
    fixed = np.zeros(6)
    constraints = [
        PoseConstraint(scene, "", foot, -fixed, fixed, tform)
        for foot, tform in zip(FEET, feet_tforms)
    ]
    com_constraint = CenterOfMassConstraint(
        scene,
        "",
        np.array([*(feet_middle - COM_MARGIN), -np.inf]),
        np.array([*(feet_middle + COM_MARGIN), np.inf]),
    )
    constraints.append(com_constraint)
    tilt = np.array([np.inf, np.inf, np.inf, TORSO_TILT, TORSO_TILT, np.inf])
    constraints.append(PoseConstraint(scene, "", TORSO, -tilt, tilt, torso_tform))
    projection = ConstraintProjectorOptions(path_step_size=0.05)
    projector = ConstraintProjector(scene, "", constraints, projection)
    goal_projection = ConstraintProjectorOptions(max_iters=500)
    q_start = projector.project(q_start)
    start = JointConfiguration()
    start.positions = q_start

    rrt = RRT(
        scene,
        RRTOptions(
            max_planning_time=max_planning_time,
            max_connection_distance=1.0,
            collision_check_step_size=0.02,
            rrt_connect=True,
            constraint_projection=projection,
        ),
    )
    rrt.setRngSeed(rng_seed)
    shortcutter = PathShortcutter(
        scene,
        PathShortcuttingOptions(max_step_size=0.02, constraint_projection=projection),
    )

    if visualize:
        from pinocchio.visualize import ViserVisualizer

        model = pin.buildModelFromMJCF(MJCF_PATH)
        collision_model = pin.buildGeomFromMJCF(
            model, MJCF_PATH, pin.GeometryType.COLLISION
        )
        visual_model = pin.buildGeomFromMJCF(model, MJCF_PATH, pin.GeometryType.VISUAL)
        viz = ViserVisualizer(model, collision_model, visual_model)
        viz.initViewer(open=True, loadModel=True, host=host, port=port)
        viz.viewer.scene.add_box(
            "/bar", dimensions=BAR_SIZE, position=BAR_XYZ, color=(204, 102, 51)
        )

    # The first reach is the nominal one; with a viewer, the target then moves between runs.
    rng = np.random.default_rng(rng_seed)
    reach = REACH
    while True:
        hand_tform = hand_start.copy()
        hand_tform[:3, 3] += reach
        reach = REACH + rng.uniform(-REACH_VARIATION, REACH_VARIATION)
        if visualize:
            viz.viewer.scene.add_icosphere(
                "/target", radius=0.02, position=hand_tform[:3, 3], color=(0, 200, 0)
            )

        hand_task = FrameTask(
            oink,
            scene,
            CartesianConfiguration("", HAND, hand_tform),
            FrameTaskOptions(orientation_cost=0.0),
        )
        try:
            tic = time.perf_counter()
            q_goal = oink.solveIterativeIk(
                q_start,
                [*tasks, hand_task],
                [posture],
                [PositionLimit(oink, 1.0, max_pullback=0.1)],
                [],
                ik_options,
            )
            print(f"Whole-body IK took {1e3 * (time.perf_counter() - tic):.1f} ms.")
            # Pull the goal onto the constraints with the hand held at its target.
            hand_fixed = np.array([0.0, 0.0, 0.0, np.inf, np.inf, np.inf])
            hand_constraint = PoseConstraint(
                scene, "", HAND, -hand_fixed, hand_fixed, hand_tform
            )
            q_goal = ConstraintProjector(
                scene, "", [*constraints, hand_constraint], goal_projection
            ).project(q_goal)
            if q_goal is None:
                raise RuntimeError("The goal does not project onto the constraints.")
            blocked = hasCollisionsAlongPath(scene, q_start, q_goal, 0.01)
            print(
                f"The straight line to the goal is {'blocked' if blocked else 'free'}."
            )

            goal = JointConfiguration()
            goal.positions = q_goal
            tic = time.perf_counter()
            path = rrt.plan(start, goal, constraints)
            print(
                f"RRT-Connect over {q_start.size - 1} degrees of freedom took"
                f" {time.perf_counter() - tic:.2f} s for {len(path.positions)} waypoints."
            )
            tic = time.perf_counter()
            path = shortcutter.shortcut(path, constraints)
            print(
                f"Shortcutting took {time.perf_counter() - tic:.2f} s, leaving"
                f" {len(path.positions)} waypoints."
            )

            # The base's velocities and accelerations are limited and reported in its own frame.
            trajectory = PathParameterizerTOPPRA(scene, "").generate(
                path, TOPPRAOptions(dt=0.01, mode=SplineFittingMode.Adaptive)
            )
        except RuntimeError as error:
            if not visualize:
                raise
            print(f"Skipping this target: {error}")
            continue

        foot_drift = max(
            np.linalg.norm(scene.forwardKinematics(q, foot)[:3, 3] - tform[:3, 3])
            for q in trajectory.positions
            for foot, tform in zip(FEET, feet_tforms)
        )
        com_drift = max(
            np.max(np.abs(com_constraint.computeCenterOfMass(q)[:2] - feet_middle))
            for q in trajectory.positions
        )
        num_collisions = sum(scene.hasCollisions(q) for q in trajectory.positions)
        hand_error = np.linalg.norm(
            scene.forwardKinematics(trajectory.positions[-1], HAND)[:3, 3]
            - hand_tform[:3, 3]
        )
        print(
            f"Trajectory lasts {trajectory.times[-1]:.2f} s with {num_collisions} states in"
            f" collision. The feet move at most {1e3 * foot_drift:.1f} mm, the center of mass"
            f" strays at most {1e3 * com_drift:.0f} mm from the middle of the feet, and the hand"
            f" ends {1e3 * hand_error:.1f} mm from its target."
        )
        if not visualize:
            return

        visualizeJointTrajectory(viz, scene, trajectory, [HAND], (0, 100, 200))
        for _ in range(2):
            for q in trajectory.positions:
                viz.display(q)
                time.sleep(0.01)
            time.sleep(1.0)


if __name__ == "__main__":
    tyro.cli(main)
