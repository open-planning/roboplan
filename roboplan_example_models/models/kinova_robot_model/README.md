These files were generated from the [`ros2_kortex`](https://github.com/Kinovarobotics/ros2_kortex) repository.

Additionally, the Robotiq gripper meshes come from the [`ros2_robotiq_gripper`](https://github.com/PickNikRobotics/ros2_robotiq_gripper) repository.

## Modifications

- All visual and collision meshes were decimated to reduce file size, except `meshes/collision/end_effector_link.STL`.
- The arm link collision geometries in `kinova_robotiq.urdf` use the meshes in `meshes/collision` instead of the visual meshes.
