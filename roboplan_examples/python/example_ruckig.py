#!/usr/bin/env python3
"""
Example demonstrating offline and online jerk-limited trajectory generation with Ruckig.

Generates a point-to-point jerk-limited trajectory on a UR5 arm, then runs an online
control loop that retargets mid-motion while honoring velocity, acceleration, and jerk limits.
"""

import numpy as np
import tyro

from roboplan.core import (
    JointConfiguration,
    JointTrajectory,
    Scene,
    loadJointLimitsConfig,
    loadUrdfSceneDescription,
)
from roboplan.example_models import get_package_models_dir, get_package_share_dir
from roboplan.ruckig import RuckigOptions, RuckigStatus, TrajectoryGeneratorRuckig


def main(dt: float = 0.01, switch_step: int = 40, plot: bool = False) -> None:
    models_dir = get_package_models_dir() / "ur_robot_model"
    description = loadUrdfSceneDescription(
        models_dir / "ur5_gripper.urdf", [get_package_share_dir()]
    )
    scene = Scene("example_ruckig_scene", description)
    scene.importJointLimitsFromConfig(
        loadJointLimitsConfig(models_dir / "ur5_config.yaml")
    )
    scene.importSrdf((models_dir / "ur5_gripper.srdf").read_text())

    options = RuckigOptions(dt=dt)
    ruckig = TrajectoryGeneratorRuckig(scene, "arm", options)

    start = JointConfiguration()
    start.joint_names = ruckig.getJointNames()
    start.positions = np.zeros(6)

    target_a = JointConfiguration()
    target_a.joint_names = ruckig.getJointNames()
    target_a.positions = np.array([0.8, -0.5, 0.7, -0.4, 0.6, -0.9])

    target_b = JointConfiguration()
    target_b.joint_names = ruckig.getJointNames()
    target_b.positions = np.array([-0.5, -0.8, 1.0, -0.6, -0.4, 0.5])

    offline_traj = ruckig.generate(start, target_a)
    print(
        f"Offline trajectory: {len(offline_traj.times)} samples, "
        f"duration {offline_traj.times[-1]:.3f} s"
    )

    recorded = JointTrajectory()
    recorded.joint_names = ruckig.getJointNames()
    current = start
    t = 0.0
    for step_idx in range(2000):
        active_target = target_b if step_idx >= switch_step else target_a
        step = ruckig.update(current, active_target)
        if step.new_calculation:
            print(f"Step {step_idx}: recalculated (duration {step.duration:.3f} s)")
        recorded.times.append(t)
        recorded.positions.append(step.state.positions)
        recorded.velocities.append(step.state.velocities)
        recorded.accelerations.append(step.state.accelerations)
        current = step.state
        t += dt
        if step_idx >= switch_step and step.status == RuckigStatus.Finished:
            print(f"Reached retargeted goal in {step_idx + 1} steps ({t:.3f} s)")
            break

    if plot:
        import matplotlib.pyplot as plt

        from roboplan.visualization import plotJointTrajectory

        plotJointTrajectory(
            recorded,
            scene,
            group_name="arm",
            title="Ruckig Online Retargeting Trajectory",
            positions=True,
            velocities=True,
            accelerations=True,
        )
        plt.show()


if __name__ == "__main__":
    tyro.cli(main)
