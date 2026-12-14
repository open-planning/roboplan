^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package roboplan_examples
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.9.0 (2026-12-14)
------------------
* Add `q_reference` to RRT, path shortcutting, SimpleIk, and TOPPRA (`#420 <https://github.com/open-planning/roboplan/issues/420>`_)
* Remove hpp-fcl backwards compatibility includes/imports (`#418 <https://github.com/open-planning/roboplan/issues/418>`_)
* Add NamedJointState support (`#411 <https://github.com/open-planning/roboplan/issues/411>`_)
* Singularity threshold in OInK FrameTask and tune example defaults (`#401 <https://github.com/open-planning/roboplan/issues/401>`_)
* Add Scene::removeGroup (`#400 <https://github.com/open-planning/roboplan/issues/400>`_)
* Do not copy in Scene::getJointInfo() and Scene::getJointGroupInfo() (`#395 <https://github.com/open-planning/roboplan/issues/395>`_)
* Contributors: Andrew Hoelscher, Ortisa Poci, Laiba Zahid, Sebastian Castro

0.8.0 (2026-10-31)
------------------
* Cartesian path planning robustness improvements (`#393 <https://github.com/open-planning/roboplan/issues/393>`_)
* Repo passthrough before 0.8.0 release (`#392 <https://github.com/open-planning/roboplan/issues/392>`_)
* Enable constraint projection in path shortcutting (`#387 <https://github.com/open-planning/roboplan/issues/387>`_)
* Fix lighting in MuJoCo example (`#389 <https://github.com/open-planning/roboplan/issues/389>`_)
* Add bimanual pick-and-place example for TiagoPro (`#381 <https://github.com/open-planning/roboplan/issues/381>`_)
* Iterative interface for OInK (`#371 <https://github.com/open-planning/roboplan/issues/371>`_)
* Change OInK to solve cascade of QPs + add Relative pose constraint (`#363 <https://github.com/open-planning/roboplan/issues/363>`_)
* Add benchmarks and actually check CI (`#357 <https://github.com/open-planning/roboplan/issues/357>`_)
* Add Stretch 4 PG4 gripper model  (`#374 <https://github.com/open-planning/roboplan/issues/374>`_)
* Load joint limits in C++ Cartesian planning example (`#368 <https://github.com/open-planning/roboplan/issues/368>`_)
* Add support for multiple goals in RRT (`#361 <https://github.com/open-planning/roboplan/issues/361>`_)
* Add TIAGo Pro example model + pick example (`#365 <https://github.com/open-planning/roboplan/issues/365>`_)
* Add an example that uses the attach/detach API (`#359 <https://github.com/open-planning/roboplan/issues/359>`_)
* Convert MuJoCo RRT example to do pick and place (`#358 <https://github.com/open-planning/roboplan/issues/358>`_)
* Contributors: Andrew Hoelscher, Erik Holum, Ola Ghattas, Sebastian Castro

0.7.0 (2026-09-19)
------------------
* Improve MuJoCo RRT example (`#349 <https://github.com/open-planning/roboplan/issues/349>`_)
* Pre-0.7.0 docs and consistency passthrough (`#324 <https://github.com/open-planning/roboplan/issues/324>`_)
* Move YAML loading out of constructor (`#348 <https://github.com/open-planning/roboplan/issues/348>`_)
* Add group helpers, exercise them via new `importSrdf` (`#344 <https://github.com/open-planning/roboplan/issues/344>`_)
* Add helper function to allow all adjacent links to collide (`#342 <https://github.com/open-planning/roboplan/issues/342>`_)
* Move file I/O out of Scene constructor, support loading MJCF (`#300 <https://github.com/open-planning/roboplan/issues/300>`_)
* Add ruff check (`#336 <https://github.com/open-planning/roboplan/issues/336>`_)
* Switch from Black to `ruff format` (`#335 <https://github.com/open-planning/roboplan/issues/335>`_)
* Rename roboplan-core's export target (`#329 <https://github.com/open-planning/roboplan/issues/329>`_)
* Utilities to filter robot model from point cloud (`#292 <https://github.com/open-planning/roboplan/issues/292>`_)
* General CMake cleanup (`#319 <https://github.com/open-planning/roboplan/issues/319>`_)
* Re-add pycollada dependency (`#321 <https://github.com/open-planning/roboplan/issues/321>`_)
* Use pixi-build to declare Conda dependencies for each package (`#301 <https://github.com/open-planning/roboplan/issues/301>`_)
* Remove cmake build-time package config hack (`#316 <https://github.com/open-planning/roboplan/issues/316>`_)
* Add Pixi ROS targets and CI (`#308 <https://github.com/open-planning/roboplan/issues/308>`_)
* Add `cmake-format` to pre-commit, and run it (`#317 <https://github.com/open-planning/roboplan/issues/317>`_)
* Make cmeel packages independently buildable (`#312 <https://github.com/open-planning/roboplan/issues/312>`_)
* Migrate to SceneContext class for thread-safe operation (`#286 <https://github.com/open-planning/roboplan/issues/286>`_)
* Contributors: Erik Holum, Ezra Brooks, Sebastian Castro

0.6.1 (2026-08-20)
------------------
* Optionally brake to target in OInK acceleration limit (`#290 <https://github.com/open-planning/roboplan/issues/290>`_)
* Fix OInK position barrier Jacobian (`#288 <https://github.com/open-planning/roboplan/issues/288>`_)
* Fix keyboard teleop example (`#289 <https://github.com/open-planning/roboplan/issues/289>`_)
* Contributors: Sebastian Castro

0.6.0 (2026-07-31)
------------------
* Pose constraints in RRT (`#278 <https://github.com/open-planning/roboplan/issues/278>`_)
* Fix Python bindings installs for ROS + Windows (`#272 <https://github.com/open-planning/roboplan/issues/272>`_)
* Windows support through Pixi (`#271 <https://github.com/open-planning/roboplan/issues/271>`_)
* Contributors: Sebastian Castro

0.5.1 (2026-07-13)
------------------

0.5.0 (2026-07-07)
------------------
* Fix OInK instability with failures to converge (`#256 <https://github.com/open-planning/roboplan/issues/256>`_)
* Cartesian path planner (`#240 <https://github.com/open-planning/roboplan/issues/240>`_)
* Make `ConfigurationTask` runtime tunable and add `AccelerationLimit` (`#250 <https://github.com/open-planning/roboplan/issues/250>`_)
* Add broadphase culling to collision checking and self-collision barrier (`#254 <https://github.com/open-planning/roboplan/issues/254>`_)
* Add RRT* and fast-return mode (`#246 <https://github.com/open-planning/roboplan/issues/246>`_)
* add base frame support to Jacobian (`#238 <https://github.com/open-planning/roboplan/issues/238>`_)
* Speed up path shortcutting (`#236 <https://github.com/open-planning/roboplan/issues/236>`_)
* Fix the example IK python script (`#233 <https://github.com/open-planning/roboplan/issues/233>`_)
* Add Reachback mobile manipulator model (`#227 <https://github.com/open-planning/roboplan/issues/227>`_)
* Contributors: Erik Holum, Muslim Alaran, Sebastian Castro, Stephanie Eng

0.4.0 (2026-06-02)
------------------
* Modularize Python bindings (`#221 <https://github.com/open-planning/roboplan/issues/221>`_)
* OInK self-collision barrier (`#207 <https://github.com/open-planning/roboplan/issues/207>`_)
* Support priorities and nullspace projection in OInK tasks (`#206 <https://github.com/open-planning/roboplan/issues/206>`_)
* Keyboard teleoperation example (`#213 <https://github.com/open-planning/roboplan/issues/213>`_)
* Fix TOPPRA issues when using planar joints (`#216 <https://github.com/open-planning/roboplan/issues/216>`_)
* Use native mimic joint functionality in Pinocchio (`#214 <https://github.com/open-planning/roboplan/issues/214>`_)
* Support planar joints (`#209 <https://github.com/open-planning/roboplan/issues/209>`_)
* Add Stretch4 model (`#208 <https://github.com/open-planning/roboplan/issues/208>`_)
* Lazy import plyfile to not require it in all examples (`#194 <https://github.com/open-planning/roboplan/issues/194>`_)
* Support Pinocchio 4.0 (`#205 <https://github.com/open-planning/roboplan/issues/205>`_)
* Support dual end effectors in action chunk example (`#204 <https://github.com/open-planning/roboplan/issues/204>`_)
* Support cylinder and mesh scene collision objects (`#197 <https://github.com/open-planning/roboplan/issues/197>`_)
* Add CartesianTrajectory type (`#203 <https://github.com/open-planning/roboplan/issues/203>`_)
* Add OInK action chunk tracking example (`#196 <https://github.com/open-planning/roboplan/issues/196>`_)
* Add SE3 low-pass filter C++ library and Python bindings (`#180 <https://github.com/open-planning/roboplan/issues/180>`_)
* Contributors: Muslim Alaran, Ola Ghattas, Prajwal, Sebastian Castro

0.3.0 (2026-04-18)
------------------
* Incorporate scene and joint groups into OInK (`#177 <https://github.com/open-planning/roboplan/issues/177>`_)
* Add octree support (`#139 <https://github.com/open-planning/roboplan/issues/139>`_)
* Upgrade to Pinocchio 3.9 (`#97 <https://github.com/open-planning/roboplan/issues/97>`_)
* [oink] Control Barrier Functions (`#122 <https://github.com/open-planning/roboplan/issues/122>`_)
* Adaptive TOPP-RA trajectory generation (`#166 <https://github.com/open-planning/roboplan/issues/166>`_)
* Add spline fitting options to TOPP-RA (`#165 <https://github.com/open-planning/roboplan/issues/165>`_)
* Add bisection option when checking collisions along path and optimize RRT visualization (`#164 <https://github.com/open-planning/roboplan/issues/164>`_)
* Add viser buttons to RRT example (`#163 <https://github.com/open-planning/roboplan/issues/163>`_)
* Simplify oink frame task and use model joint limits for velocity constraints (`#143 <https://github.com/open-planning/roboplan/issues/143>`_)
* Contributors: Cihat Kurtuluş Altıparmak, Sebastian Castro, Sebastian Jahr

0.2.0 (2026-02-16)
------------------
* Expose oink solver regularization as argument (`#136 <https://github.com/open-planning/roboplan/issues/136>`_)
* Simplify FrameTask interface and allow modifying target transforms at runtime (`#131 <https://github.com/open-planning/roboplan/issues/131>`_)
* Separates 6D IK error tolerance into linear (meters) and angular (radians) components (`#128 <https://github.com/open-planning/roboplan/issues/128>`_)
* Support multiple tip frames in simple IK (`#125 <https://github.com/open-planning/roboplan/issues/125>`_)
* Remove lambdas from oink python bindings and use Eigen::Ref (`#119 <https://github.com/open-planning/roboplan/issues/119>`_)
* Aggregated Init SimpleIkOptions and RRTOptions constructor bindings (`#120 <https://github.com/open-planning/roboplan/issues/120>`_)
* Optimal differential IK solver (`#110 <https://github.com/open-planning/roboplan/issues/110>`_)
* Contributors: Sanjeev, Sebastian Castro, Sebastian Jahr

0.1.0 (2026-01-19)
------------------
* Add SO-101 arm model (`#106 <https://github.com/open-planning/roboplan/issues/106>`_)
* Extract visualize_joint_trajectory from example_rrt.py (`#98 <https://github.com/open-planning/roboplan/issues/98>`_)
* Organize examples (`#95 <https://github.com/open-planning/roboplan/issues/95>`_)
* Add collision checking, random restarts, and max time to simple IK solver (`#86 <https://github.com/open-planning/roboplan/issues/86>`_)
* Add xacro as a rosdep for the examples (`#78 <https://github.com/open-planning/roboplan/issues/78>`_)
* Support joint groups (`#64 <https://github.com/open-planning/roboplan/issues/64>`_)
* Reorder ament_cmake include in CMakeLists to resolve test and symlink install issues (`#63 <https://github.com/open-planning/roboplan/issues/63>`_)
* Organize Python bindings (`#51 <https://github.com/open-planning/roboplan/issues/51>`_)
* Visualize RRTs with Viser (`#25 <https://github.com/open-planning/roboplan/issues/25>`_)
* First vanilla RRT implementation with dynotree (`#16 <https://github.com/open-planning/roboplan/issues/16>`_)
* Collision checking functionality (`#10 <https://github.com/open-planning/roboplan/issues/10>`_)
* Generate random positions from scene (`#8 <https://github.com/open-planning/roboplan/issues/8>`_)
* Move models to `roboplan_example_models` package (`#7 <https://github.com/open-planning/roboplan/issues/7>`_)
* Update the example target in the README (`#4 <https://github.com/open-planning/roboplan/issues/4>`_)
* Add simple IK solver (`#3 <https://github.com/open-planning/roboplan/issues/3>`_)
* Reorganize packages (`#2 <https://github.com/open-planning/roboplan/issues/2>`_)
* Contributors: Erik Holum, Sebastian Castro, Sebastian Jahr
