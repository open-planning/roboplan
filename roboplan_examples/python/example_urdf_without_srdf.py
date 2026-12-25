#!/usr/bin/env python3

import numpy as np

from roboplan.core import (
    JointConfiguration,
    PathShortcutter,
    PathShortcuttingOptions,
    Scene,
    loadJointLimitsConfig,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.rrt import RRT, RRTOptions
from roboplan.toppra import PathParameterizerTOPPRA, SplineFittingMode, TOPPRAOptions


def main() -> None:
    package_paths = [get_package_share_dir()]
    model_dir = get_package_models_dir() / "kinova_robot_model"
    urdf_path = model_dir / "kinova_robotiq.urdf"
    yaml_config_path = model_dir / "kinova_robotiq_config.yaml"

    # Build the scene from URDF alone (no SRDF).
    scene = Scene(
        "urdf_only_scene",
        loadUrdfSceneDescription(urdf_path, package_paths),
    )

    # URDF specifies position and velocity limits only; load acceleration/jerk
    # overrides for TOPP-RA.
    scene.importJointLimitsFromConfig(loadJointLimitsConfig(yaml_config_path))

    # Define the planning group and a named state (radians, even for continuous joints).
    scene.addGroupFromChain("arm", "base_link", "end_effector_link")
    scene.addNamedJointState(
        "arm",
        "home",
        {
            "joint_1": [0.0],
            "joint_2": [0.26],
            "joint_3": [np.pi],
            "joint_4": [-2.27],
            "joint_5": [0.0],
            "joint_6": [0.96],
            "joint_7": [np.pi / 2],
        },
    )
    q_home = scene.getNamedJointStatePositions("arm", "home")

    # Without an SRDF, all self-collision pairs start enabled.
    print(f"Colliding pairs initially: {len(scene.getCollidingPairs(q_home))}")
    scene.allowAdjacentLinkCollisions()
    remaining_pairs = scene.getCollidingPairs(q_home)
    print(f"Colliding pairs after allowAdjacentLinkCollisions(): {remaining_pairs}")
    scene.setCollisions(remaining_pairs, False)
    print(f"Collisions at home after setCollisions(): {scene.hasCollisions(q_home)}")

    print(scene)

    # Plan, shortcut, and time-parameterize a motion using the configured arm group.
    arm_info = scene.getJointGroupInfo("arm")
    scene.setRngSeed(0)
    scene.setJointPositions(q_home)
    q_goal = scene.randomCollisionFreePositions(arm_info.joint_names, q_home)
    if q_goal is None:
        raise RuntimeError("Failed to sample a collision-free goal configuration")

    start = JointConfiguration(arm_info.joint_names, q_home[arm_info.q_indices])
    goal = JointConfiguration(arm_info.joint_names, q_goal[arm_info.q_indices])

    rrt_options = RRTOptions(
        group_name="arm",
        max_connection_distance=3.0,
        collision_check_step_size=0.05,
        max_nodes=2000,
        max_planning_time=5.0,
        rrt_connect=True,
    )
    rrt = RRT(scene, rrt_options)
    rrt.setRngSeed(0)

    path = rrt.plan(start, goal)
    shortcutter = PathShortcutter(
        scene,
        PathShortcuttingOptions(
            group_name="arm",
            max_step_size=rrt_options.collision_check_step_size,
            max_iters=100,
        ),
    )
    short_path = shortcutter.shortcut(path)

    toppra = PathParameterizerTOPPRA(scene, "arm")
    traj = toppra.generate(
        short_path,
        TOPPRAOptions(dt=0.01, mode=SplineFittingMode.Hermite),
    )
    print(
        f"Planned {len(path.positions)} waypoints "
        f"(shortcut to {len(short_path.positions)}), "
        f"trajectory duration: {traj.times[-1]:.3f} s"
    )


if __name__ == "__main__":
    main()
