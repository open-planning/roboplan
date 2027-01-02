"""
Unit tests for scenes in RoboPlan.
"""

from pathlib import Path

import numpy as np
import pinocchio as pin
import pytest

from roboplan.core import (
    Box,
    Cylinder,
    JointType,
    Mesh,
    Scene,
    SceneContext,
    Sphere,
    hasCollisionsAlongPath,
    loadJointLimitsConfig,
    loadMjcfModel,
    loadUrdfSceneDescription,
    loadUrdfSceneDescriptionFromXml,
)
from roboplan.example_models import get_install_prefix

URDF = """
<robot name="robot">
  <link name="base_link"/>
  <link name="link1" />
  <link name="link2" />
  <link name="link3" />
  <joint name="continuous_joint" type="continuous">
    <parent link="base_link"/>
    <child link="link1"/>
    <origin xyz="0 0 0" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
  </joint>
  <joint name="revolute_joint" type="revolute">
    <parent link="link1"/>
    <child link="link2"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
  </joint>
  <joint name="mimic_joint" type="revolute">
    <parent link="link2"/>
    <child link="link3"/>
    <origin xyz="0 0 0.5" rpy="0 0 0"/>
    <axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="100" velocity="1.0"/>
    <mimic joint="revolute_joint" multiplier="1.0" offset="0.0"/>
  </joint>
</robot>
"""

SRDF = """
<robot name="robot">
  <group name="arm">
    <joint name="revolute_joint"/>
    <joint name="mimic_joint"/>
  </group>
  <disable_collisions link1="base_link" link2="link1" reason="Adjacent"/>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
  <disable_collisions link1="link2" link2="link3" reason="Adjacent"/>
</robot>
"""


@pytest.fixture
def test_scene() -> Scene:
    roboplan_examples_dir = Path(get_install_prefix()) / "share"
    roboplan_models_dir = roboplan_examples_dir / "roboplan_example_models" / "models"
    urdf_path = roboplan_models_dir / "ur_robot_model" / "ur5_gripper.urdf"
    srdf_path = roboplan_models_dir / "ur_robot_model" / "ur5_gripper.srdf"
    package_paths = [roboplan_examples_dir]
    yaml_config_path = roboplan_models_dir / "ur_robot_model" / "ur5_config.yaml"

    description = loadUrdfSceneDescription(urdf_path, package_paths)
    scene = Scene("test_scene", description)
    scene.importJointLimitsFromConfig(loadJointLimitsConfig(yaml_config_path))
    scene.importSrdf(srdf_path.read_text())
    return scene


def test_scene_properties(test_scene: Scene) -> None:
    assert test_scene.getName() == "test_scene"
    expected_joint_names = [
        "shoulder_pan_joint",
        "shoulder_lift_joint",
        "elbow_joint",
        "wrist_1_joint",
        "wrist_2_joint",
        "wrist_3_joint",
    ]
    assert test_scene.getJointNames() == expected_joint_names
    assert test_scene.getJointNamesWithMimics() == expected_joint_names
    assert np.allclose(
        test_scene.getCurrentJointPositionsWithMimics(),
        test_scene.getCurrentJointPositions(),
    )

    joint_info = test_scene.getJointInfo("shoulder_pan_joint")
    assert joint_info.type == JointType.REVOLUTE
    assert joint_info.num_position_dofs == 1
    assert joint_info.num_velocity_dofs == 1
    assert np.allclose(joint_info.limits.min_position, np.array([-np.pi]))
    assert np.allclose(joint_info.limits.max_position, np.array([np.pi]))
    assert np.allclose(joint_info.limits.max_velocity, np.array([3.15]))
    assert np.allclose(joint_info.limits.max_acceleration, np.array([5.0]))
    assert np.allclose(joint_info.limits.max_jerk, np.array([10.0]))

    print(test_scene)  # Test printing for good measure


def test_joint_velocity_indices(test_scene: Scene) -> None:
    joint_name = test_scene.getJointNames()[0]
    indices = test_scene.getJointVelocityIndices([joint_name])
    assert indices.dtype == np.int32
    assert len(indices) == 1
    with pytest.raises(ValueError):
        test_scene.getJointVelocityIndices(["no_such_joint"])


def test_random_positions(test_scene: Scene) -> None:
    # Test subsequent pseudorandom values.
    orig_random_positions = test_scene.randomPositions()
    new_random_positions = test_scene.randomPositions()
    assert np.all(np.not_equal(orig_random_positions, new_random_positions))

    # Test seeded values.
    test_scene.setRngSeed(1234)
    orig_seeded_positions = test_scene.randomPositions()
    test_scene.setRngSeed(1234)  # reset seed
    new_seeded_positions = test_scene.randomPositions()
    assert np.all(np.equal(orig_seeded_positions, new_seeded_positions))


def test_random_collision_free_positions_for_joint_subset(test_scene: Scene) -> None:
    # Only the requested joints are sampled; every other entry comes from the reference.
    joint_names = ["wrist_1_joint", "wrist_2_joint", "wrist_3_joint"]
    q_reference = np.array([0.5, -1.0, 1.0, 0.0, 0.0, 0.0])
    q = test_scene.randomCollisionFreePositions(joint_names, q_reference)
    assert q is not None
    np.testing.assert_array_equal(q[:3], q_reference[:3])
    assert not np.array_equal(q[3:], q_reference[3:])
    assert not test_scene.hasCollisions(q)


def test_collision_check(test_scene: Scene) -> None:
    # Collision free
    q_free = np.array([0.0, -1.57, 0.0, 0.0, 0.0, 0.0])
    assert not test_scene.hasCollisions(q_free)

    # In collision
    q_coll = np.array([0.0, -1.57, 3.0, 0.0, 0.0, 0.0])
    assert test_scene.hasCollisions(q_coll)


def test_scene_context_distance_jacobian(test_scene: Scene) -> None:
    context = SceneContext(test_scene)
    q = np.array([0.5, -1.0, 1.0, 0.3, -0.4, 0.2])
    context.computeDistances(q)
    context.computeJointJacobians(q)

    nv = len(q)  # The UR5 has only revolute joints, so nv == nq.
    rows = [context.computeDistanceJacobian(k) for k in range(5)]
    for row in rows:
        assert row.shape == (nv,)
        assert np.all(np.isfinite(row))
    assert any(np.any(row != 0.0) for row in rows)

    with pytest.raises(ValueError):
        context.computeDistanceJacobian(10**6)


def test_collision_check_along_path(test_scene: Scene) -> None:
    # Collision free
    q_start_free = np.array([0.0, -1.57, 0.0, 0.0, 0.0, 0.0])
    q_end_free = np.array([1.0, -1.57, 1.57, 0.0, 0.0, 0.0])
    assert not hasCollisionsAlongPath(test_scene, q_start_free, q_end_free, 0.05)

    # In collision
    q_end_coll = np.array([0.0, -1.57, 3.0, 0.0, 0.0, 0.0])
    assert hasCollisionsAlongPath(test_scene, q_start_free, q_end_coll, 0.05)


def test_create_frame_map(test_scene: Scene) -> None:
    roboplan_examples_dir = Path(get_install_prefix()) / "share"
    roboplan_models_dir = roboplan_examples_dir / "roboplan_example_models" / "models"
    urdf_path = roboplan_models_dir / "ur_robot_model" / "ur5_gripper.urdf"
    package_paths = [roboplan_examples_dir]
    model, _, _ = pin.buildModelsFromUrdf(urdf_path, package_dirs=package_paths)
    for frame in model.frames:
        if frame.name == "universe":
            continue
        assert test_scene.getFrameId(frame.name) == model.getFrameId(frame.name)


def test_collision_geometry(test_scene: Scene) -> None:
    # Nominally, this configuration is collision free
    q = np.zeros(6)
    assert not test_scene.hasCollisions(q)

    # Add some collision objects
    color = np.array([0.5, 0.5, 0.5, 0.5])
    box_tform = np.eye(4)
    box_tform[2, 3] = 1.0  # z position
    test_scene.addBoxGeometry(
        "test_box", "universe", Box(1.0, 1.0, 0.5), box_tform, color
    )

    sphere_tform = np.eye(4)
    sphere_tform[0, 3] = 3.0  # x position
    test_scene.addSphereGeometry(
        "test_sphere", "universe", Sphere(0.5), sphere_tform, color
    )

    cylinder_tform = np.eye(4)
    cylinder_tform[0, 3] = -3.0  # x position
    test_scene.addCylinderGeometry(
        "test_cylinder", "universe", Cylinder(0.25, 1.0), cylinder_tform, color
    )

    assert not test_scene.hasCollisions(q)  # should still be collision free

    # Now move one of the collision objects to be in collision.
    sphere_tform[0, 3] = 0.0
    test_scene.updateGeometryPlacement("test_sphere", "universe", sphere_tform)
    assert test_scene.hasCollisions(q)

    # Remove the collision object and verify that the robot is no longer in collision.
    test_scene.removeGeometry("test_sphere")
    assert not test_scene.hasCollisions(q)

    # Move the cylinder so it is in collision with the robot.
    cylinder_tform[0, 3] = 0.0
    test_scene.updateGeometryPlacement("test_cylinder", "universe", cylinder_tform)
    assert test_scene.hasCollisions(q)

    # Remove the cylinder and verify that the robot is no longer in collision.
    test_scene.removeGeometry("test_cylinder")
    assert not test_scene.hasCollisions(q)


def test_collision_mesh_geometry(test_scene: Scene) -> None:
    # Nominally, this configuration is collision free
    q = np.zeros(6)
    assert not test_scene.hasCollisions(q)

    color = np.array([0.5, 0.5, 0.5, 0.5])

    # Resolve mesh paths from the example models package.
    roboplan_examples_dir = Path(get_install_prefix()) / "share"
    roboplan_models_dir = roboplan_examples_dir / "roboplan_example_models" / "models"
    stl_path = (
        roboplan_models_dir / "ur_robot_model" / "meshes" / "collision" / "wrist3.stl"
    )
    dae_path = (
        roboplan_models_dir / "ur_robot_model" / "meshes" / "visual" / "wrist3.dae"
    )

    # Place both meshes overlapping the robot base so they are in collision.
    in_collision_tform = np.eye(4)
    test_scene.addMeshGeometry(
        "test_stl_mesh", "universe", Mesh(stl_path), in_collision_tform, color
    )
    assert test_scene.hasCollisions(q)

    test_scene.addMeshGeometry(
        "test_dae_mesh", "universe", Mesh(dae_path), in_collision_tform, color
    )
    assert test_scene.hasCollisions(q)

    # Move both meshes far away so they are no longer in collision.
    collision_free_tform = np.eye(4)
    collision_free_tform[0, 3] = 5.0
    test_scene.updateGeometryPlacement(
        "test_stl_mesh", "universe", collision_free_tform
    )
    collision_free_tform[0, 3] = -5.0
    test_scene.updateGeometryPlacement(
        "test_dae_mesh", "universe", collision_free_tform
    )
    assert not test_scene.hasCollisions(q)


def test_set_collisions(test_scene: Scene) -> None:
    # Nominally, this configuration is collision free
    q = np.zeros(6)
    assert not test_scene.hasCollisions(q)

    # Add a collision object such that the configuration is in collision.
    sphere_tform = np.eye(4)
    sphere_tform[0, 3] = 0.6
    test_scene.addSphereGeometry(
        "test_sphere",
        "universe",
        Sphere(0.1),
        sphere_tform,
        np.array([0.5, 0.5, 0.5, 0.5]),
    )
    assert test_scene.hasCollisions(q)

    # Frame names should resolve to their collision geometries.
    test_scene.setCollisions("forearm_link", "test_sphere", False)
    assert not test_scene.hasCollisions(q)

    # Now re-add the collision pair, which should re-enable collision.
    test_scene.setCollisions("test_sphere", "forearm_link", True)
    assert test_scene.hasCollisions(q)


def test_clone(test_scene: Scene) -> None:
    q = np.zeros(6)
    test_scene.addSphereGeometry(
        "test_sphere",
        "universe",
        Sphere(0.1),
        np.array([[1, 0, 0, 0.6], [0, 1, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]),
        np.array([0.5, 0.5, 0.5, 0.5]),
    )

    clone = test_scene.clone("clone")
    assert clone.getName() == "clone"
    assert test_scene.clone().getName() == test_scene.getName()
    assert clone.hasCollisions(q)

    # Changes to the clone don't affect the original.
    clone.removeGeometry("test_sphere")
    assert not clone.hasCollisions(q)
    assert test_scene.hasCollisions(q)

    # An unknown body name should raise.
    with pytest.raises(RuntimeError) as exc_info:
        test_scene.setCollisions("nonexistent_link", "test_sphere", True)
    expected_error = (
        "Could not set collisions: Could not get collision geometry IDs: "
        "Frame name 'nonexistent_link' not found in frame_map_."
    )
    assert str(exc_info.value) == expected_error


def test_get_colliding_pairs(test_scene: Scene) -> None:
    q = np.zeros(6)
    assert test_scene.getCollidingPairs(q) == []

    # The sphere comes after forearm_link in the collision model but its name sorts
    # before it, so the pair has to be reordered.
    sphere_tform = np.eye(4)
    sphere_tform[0, 3] = 0.6
    test_scene.addSphereGeometry(
        "a_sphere",
        "universe",
        Sphere(0.1),
        sphere_tform,
        np.array([0.5, 0.5, 0.5, 0.5]),
    )
    pairs = test_scene.getCollidingPairs(q)
    assert ("a_sphere", "forearm_link") in pairs
    assert all(body1 <= body2 for body1, body2 in pairs)
    assert pairs == sorted(set(pairs))

    # The pairs can be passed to setCollisions as they are.
    test_scene.setCollisions(pairs, False)
    assert not test_scene.hasCollisions(q)


@pytest.fixture
def clearance_scene() -> Scene:
    scene = Scene("clearance", loadUrdfSceneDescriptionFromXml(URDF))
    pose = np.eye(4)
    scene.addSphereGeometry("link1_tool", "link1", Sphere(0.05), pose, np.ones(4))
    pose[0, 3] = 0.105  # 5 mm between the surfaces.
    scene.addSphereGeometry("fixture", "universe", Sphere(0.05), pose, np.ones(4))
    return scene


def test_collision_margins(clearance_scene: Scene) -> None:
    scene = clearance_scene
    q = scene.getCurrentJointPositions()
    exact = SceneContext(scene)
    scene.setCollisionMargins(0.01)
    assert scene.hasCollisions(q)
    assert scene.getCollidingPairs(q) == [("fixture", "link1_tool")]
    assert not exact.hasCollisions(q)

    context = SceneContext(scene)
    assert context.hasCollisions(q)
    assert context.getCollidingPairs(q) == scene.getCollidingPairs(q)
    context.setCollisionMargins(0.01, {"fixture": 0.002})
    assert not context.hasCollisions(q)
    assert not context.getCollidingPairs(q)
    assert scene.hasCollisions(q)

    # The larger of two overrides wins, regardless of pair order.
    scene.setCollisionMargins(0.0, {"fixture": 0.002, "link1_tool": 0.01})
    assert scene.hasCollisions(q)
    assert SceneContext(scene).hasCollisions(q)
    scene.setCollisionMargins(0.0)
    assert not scene.hasCollisions(q)


def test_invalid_collision_margins(clearance_scene: Scene) -> None:
    scene = clearance_scene
    q = scene.getCurrentJointPositions()
    for target in (scene, SceneContext(scene)):
        target.setCollisionMargins(0.01)
        for invalid in (-1.0, np.inf, np.nan):
            with pytest.raises(RuntimeError, match="margin"):
                target.setCollisionMargins(invalid)
            with pytest.raises(RuntimeError, match="margin"):
                target.setCollisionMargins(0.0, {"fixture": invalid})
        with pytest.raises(RuntimeError, match="typo"):
            target.setCollisionMargins(0.0, {"fixture": 0.0, "typo": 0.02})
        assert target.hasCollisions(q)


def test_add_geometry_with_allowed_collision_bodies(test_scene: Scene) -> None:
    q = np.zeros(6)
    color = np.array([0.5, 0.5, 0.5, 0.5])

    # A table away from the robot, and a cube resting 1 cm into it.
    table_tform = np.eye(4)
    table_tform[:3, 3] = [2.0, 0.0, 0.5]
    test_scene.addBoxGeometry(
        "table", "universe", Box(1.0, 1.0, 0.1), table_tform, color
    )
    cube_tform = np.eye(4)
    cube_tform[:3, 3] = [2.2, 0.0, 0.59]
    test_scene.addBoxGeometry(
        "cube",
        "universe",
        Box(0.1, 0.1, 0.1),
        cube_tform,
        color,
        allowed_collision_bodies=["table"],
    )
    assert not test_scene.hasCollisions(q)

    test_scene.setCollisions("cube", "table", True)
    assert test_scene.hasCollisions(q)

    # An unknown body name should raise.
    with pytest.raises(RuntimeError) as exc_info:
        test_scene.addBoxGeometry(
            "other_cube",
            "universe",
            Box(0.1, 0.1, 0.1),
            cube_tform,
            color,
            allowed_collision_bodies=["nonexistent_link"],
        )
    expected_error = (
        "Failed to add 'other_cube': Could not get collision geometry IDs: "
        "Frame name 'nonexistent_link' not found in frame_map_."
    )
    assert str(exc_info.value) == expected_error


def test_attach_detach_object(test_scene: Scene) -> None:
    q_grasp = np.array([0.0, -1.57, 0.0, 0.0, 0.0, 0.0])
    q_place = np.array([1.0, -1.57, 1.57, 0.0, 0.0, 0.0])

    # Place a box between the gripper fingers, so it collides with them.
    tool0_T_box = np.eye(4)
    tool0_T_box[2, 3] = 0.035
    world_T_box = test_scene.forwardKinematics(q_grasp, "tool0") @ tool0_T_box
    test_scene.addBoxGeometry(
        "test_box",
        "universe",
        Box(0.065, 0.02, 0.04),
        world_T_box,
        np.array([0.5, 0.5, 0.5, 0.5]),
    )
    assert test_scene.hasCollisions(q_grasp)

    # Once attached, the box moves with the gripper without colliding with it.
    test_scene.setJointPositions(q_grasp)
    test_scene.attachObject("test_box", "tool0", ["wrist_3_link"])
    assert test_scene.isObjectAttached("test_box")
    assert not test_scene.hasCollisions(q_grasp)
    assert not test_scene.hasCollisions(q_place)

    # Once detached, the box stays where it was released.
    test_scene.setJointPositions(q_place)
    test_scene.detachObject("test_box")
    assert not test_scene.isObjectAttached("test_box")
    assert test_scene.hasCollisions(q_place)
    assert not test_scene.hasCollisions(q_grasp)


def test_attach_detach_errors(test_scene: Scene) -> None:
    test_scene.addBoxGeometry(
        "test_box",
        "universe",
        Box(0.05, 0.05, 0.05),
        np.eye(4),
        np.array([0.5, 0.5, 0.5, 0.5]),
    )

    with pytest.raises(RuntimeError) as exc_info:
        test_scene.detachObject("test_box")
    assert str(exc_info.value) == "Object 'test_box' is not attached. Cannot detach."

    with pytest.raises(RuntimeError) as exc_info:
        test_scene.reparentAttachedObject("test_box", "tool0")
    assert str(exc_info.value) == "Object 'test_box' is not attached. Cannot reparent."

    test_scene.attachObject("test_box", "tool0")
    with pytest.raises(RuntimeError) as exc_info:
        test_scene.attachObject("test_box", "wrist_3_link")
    expected_error = (
        "Object 'test_box' is already attached. Use reparentAttachedObject to move it."
    )
    assert str(exc_info.value) == expected_error

    with pytest.raises(RuntimeError) as exc_info:
        test_scene.removeGeometry("test_box")
    expected_error = "Object 'test_box' is attached. Call detachObject first."
    assert str(exc_info.value) == expected_error

    # Handing the object over to another frame keeps it attached.
    test_scene.reparentAttachedObject("test_box", "wrist_1_link", tform=np.eye(4))
    assert test_scene.isObjectAttached("test_box")
    test_scene.detachObject("test_box")
    test_scene.removeGeometry("test_box")


def test_allow_adjacent_link_collisions() -> None:
    roboplan_examples_dir = Path(get_install_prefix()) / "share"
    roboplan_models_dir = roboplan_examples_dir / "roboplan_example_models" / "models"
    urdf_path = roboplan_models_dir / "ur_robot_model" / "ur5_gripper.urdf"
    package_paths = [roboplan_examples_dir]

    scene = Scene(
        "test_scene",
        loadUrdfSceneDescription(urdf_path, package_paths),
    )

    # Without an SRDF every self-collision pair is active, so even the neutral configuration
    # reports the adjacent links as colliding.
    q_free = np.array([0.0, -1.57, 0.0, 0.0, 0.0, 0.0])
    assert scene.hasCollisions(q_free)

    scene.allowAdjacentLinkCollisions()
    assert not scene.hasCollisions(q_free)

    # Non-adjacent links must still be checked.
    q_coll = np.array([0.0, -1.57, 3.0, 0.0, 0.0, 0.0])
    assert scene.hasCollisions(q_coll)


def test_position_limits_vector(test_scene: Scene) -> None:
    expected_lower_limits = np.array(
        [-3.14159, -3.14159, -3.14159, -3.14159, -3.14159, -3.14159]
    )
    expected_upper_limits = np.array(
        [3.14159, 3.14159, 3.14159, 3.14159, 3.14159, 3.14159]
    )

    # Default group (all joints)
    lower_limits, upper_limits = test_scene.getPositionLimitVectors()
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)

    # Specific group (in this case, it's the same as all joints)
    lower_limits, upper_limits = test_scene.getPositionLimitVectors("arm")
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)


def test_velocity_limits_vector(test_scene: Scene) -> None:
    expected_lower_limits = np.array([-3.15, -3.15, -3.15, -3.2, -3.2, -3.2])
    expected_upper_limits = np.array([3.15, 3.15, 3.15, 3.2, 3.2, 3.2])

    # Default group (all joints)
    lower_limits, upper_limits = test_scene.getVelocityLimitVectors()
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)

    # Specific group (in this case, it's the same as all joints)
    lower_limits, upper_limits = test_scene.getVelocityLimitVectors("arm")
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)


def test_acceleration_limits_vector(test_scene: Scene) -> None:
    expected_lower_limits = np.array([-5.0, -5.0, -5.0, -5.0, -5.0, -5.0])
    expected_upper_limits = np.array([5.0, 5.0, 5.0, 5.0, 5.0, 5.0])

    # Default group (all joints)
    lower_limits, upper_limits = test_scene.getAccelerationLimitVectors()
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)

    # Specific group (in this case, it's the same as all joints)
    lower_limits, upper_limits = test_scene.getAccelerationLimitVectors("arm")
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)


def test_jerk_limits_vector(test_scene: Scene) -> None:
    expected_lower_limits = np.array([-10.0, -10.0, -10.0, -10.0, -10.0, -10.0])
    expected_upper_limits = np.array([10.0, 10.0, 10.0, 10.0, 10.0, 10.0])

    # Default group (all joints)
    lower_limits, upper_limits = test_scene.getJerkLimitVectors()
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)

    # Specific group (in this case, it's the same as all joints)
    lower_limits, upper_limits = test_scene.getJerkLimitVectors("arm")
    assert np.allclose(lower_limits, expected_lower_limits)
    assert np.allclose(upper_limits, expected_upper_limits)


def test_mjcf_scene(tmp_path: Path) -> None:
    mjcf_path = tmp_path / "robot.xml"
    mjcf_path.write_text(
        """
        <mujoco model="robot">
          <worldbody>
            <geom name="fixture" type="sphere" size="0.1" pos="0.205 0 0"/>
            <body name="base">
              <joint name="joint1" type="hinge" axis="0 0 1"/>
              <geom type="box" size="0.1 0.1 0.1"/>
            </body>
          </worldbody>
        </mujoco>
        """
    )
    scene = Scene("test_scene", loadMjcfModel(mjcf_path))
    assert scene.getJointNames() == ["joint1"]

    # The fixture belongs to the MJCF world, so it keeps its name.
    q = scene.getCurrentJointPositions()
    assert not scene.hasCollisions(q)
    scene.setCollisionMargins(0.0, {"fixture": 0.01})
    assert scene.getCollidingPairs(q) == [("base", "fixture")]


def test_scene_without_srdf() -> None:
    # Omitting the SRDF should still build a scene, keeping every collision pair and exposing
    # only the default whole-model joint group.
    scene = Scene("no_srdf_scene", loadUrdfSceneDescriptionFromXml(URDF))
    assert scene.getJointNames() == ["continuous_joint", "revolute_joint"]

    default_group = scene.getJointGroupInfo("")
    assert default_group.joint_names == [
        "continuous_joint",
        "revolute_joint",
        "mimic_joint",
    ]

    # SRDF-defined groups are unavailable when no SRDF is provided.
    with pytest.raises(RuntimeError):
        scene.getJointGroupInfo("arm")


def test_add_group_from_joints_chain_and_groups() -> None:
    scene = Scene("groups_scene", loadUrdfSceneDescriptionFromXml(URDF))
    scene.addGroup("arm", ["revolute_joint", "mimic_joint"])
    assert scene.getJointGroupInfo("arm").joint_names == [
        "revolute_joint",
        "mimic_joint",
    ]

    scene.addGroupFromChain("chain_group", "base_link", "link3")
    assert scene.getJointGroupInfo("chain_group").joint_names == [
        "continuous_joint",
        "revolute_joint",
        "mimic_joint",
    ]

    scene.addGroupFromGroups("arm_and_base", ["", "arm"])
    assert scene.getJointGroupInfo("arm_and_base").joint_names == [
        "continuous_joint",
        "revolute_joint",
        "mimic_joint",
        "revolute_joint",
        "mimic_joint",
    ]


def test_remove_group() -> None:
    scene = Scene("groups_scene", loadUrdfSceneDescriptionFromXml(URDF))
    scene.addGroup("arm", ["revolute_joint", "mimic_joint"])
    scene.addGroupFromGroups("arm_copy", ["arm"])

    # Removing the group works, and it can no longer be looked up
    scene.removeGroup("arm")
    with pytest.raises(RuntimeError) as exc_info:
        scene.getJointGroupInfo("arm")
    assert str(exc_info.value) == "Group name 'arm' not found in joint_group_info_map_."

    # A group built from the removed group is not affected
    assert scene.getJointGroupInfo("arm_copy").joint_names == [
        "revolute_joint",
        "mimic_joint",
    ]

    # Removing a missing group is an error
    with pytest.raises(RuntimeError) as exc_info:
        scene.removeGroup("arm")
    assert str(exc_info.value) == "Group name 'arm' not found in joint_group_info_map_."

    # Removing the default group is an error
    with pytest.raises(RuntimeError) as exc_info:
        scene.removeGroup("")
    assert str(exc_info.value) == "Cannot remove the default whole-model group."


def test_mimics() -> None:
    # Native Pinocchio mimics: mimic has no q slot; link3 pose follows revolute via FK.
    test_scene = Scene("test_scene", loadUrdfSceneDescriptionFromXml(URDF))
    test_scene.importSrdf(SRDF)
    assert test_scene.getJointNames() == ["continuous_joint", "revolute_joint"]
    assert test_scene.getJointNamesWithMimics() == [
        "continuous_joint",
        "revolute_joint",
        "mimic_joint",
    ]
    q = np.array([1.0, 0.0, 0.5])
    test_scene.setJointPositions(q)
    assert np.allclose(test_scene.getCurrentJointPositions(), q)
    assert np.allclose(
        test_scene.getCurrentJointPositionsWithMimics(), [1.0, 0.0, 0.5, 0.5]
    )
    T0 = test_scene.forwardKinematics(q, "link3")
    q[2] = 1.0
    T1 = test_scene.forwardKinematics(q, "link3")
    assert not np.allclose(T0, T1)


def test_floating_root_joint() -> None:
    floating_joint = """
  <link name="world"/>
  <joint name="root_joint" type="floating">
    <parent link="world"/>
    <child link="base_link"/>
  </joint>
</robot>
"""
    scene = Scene(
        "floating_scene",
        loadUrdfSceneDescriptionFromXml(URDF.replace("</robot>", floating_joint)),
    )
    assert scene.getJointNames()[0] == "root_joint"
    # A floating joint is 7 positions and 6 velocities; the continuous joint is 2 and 1.
    q = scene.randomPositions()
    assert q.size == 7 + 2 + 1
    assert scene.isValidConfiguration(q)
    assert scene.getJointGroupInfo("").v_indices.size == 6 + 1 + 1
