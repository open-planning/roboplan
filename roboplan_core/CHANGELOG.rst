^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package roboplan
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.9.0 (2026-12-14)
------------------
* Drop ROS 2 Kilted (`#422 <https://github.com/open-planning/roboplan/issues/422>`_)
* Add `q_reference` to RRT, path shortcutting, SimpleIk, and TOPPRA (`#420 <https://github.com/open-planning/roboplan/issues/420>`_)
* Remove hpp-fcl backwards compatibility includes/imports (`#418 <https://github.com/open-planning/roboplan/issues/418>`_)
* Disallow object names that shadow model frames (`#417 <https://github.com/open-planning/roboplan/issues/417>`_)
* Add missing `const` for Eigen::Matrix4d argument (`#416 <https://github.com/open-planning/roboplan/issues/416>`_)
* Add `clone` function for Scenes (`#414 <https://github.com/open-planning/roboplan/issues/414>`_)
* Add NamedJointState support (`#411 <https://github.com/open-planning/roboplan/issues/411>`_)
* Return colliding pairs as name pairs instead of strings (`#413 <https://github.com/open-planning/roboplan/issues/413>`_)
* Add SceneContext::computeDistanceJacobian and use it in OInK (`#408 <https://github.com/open-planning/roboplan/issues/408>`_)
* Let add*Geometry exclude collision pairs with allowed_collision_bodies (`#403 <https://github.com/open-planning/roboplan/issues/403>`_)
* Error if time-optimal Cartesian plan is in collision (`#397 <https://github.com/open-planning/roboplan/issues/397>`_)
* Add Scene::removeGroup (`#400 <https://github.com/open-planning/roboplan/issues/400>`_)
* Do not copy in Scene::getJointInfo() and Scene::getJointGroupInfo() (`#395 <https://github.com/open-planning/roboplan/issues/395>`_)
* Contributors: Andrew Hoelscher, Ortisa Poci, Laiba Zahid, Sebastian Castro, Sebastian Jahr, Michela Cavuoto

0.8.0 (2026-10-31)
------------------
* Repo passthrough before 0.8.0 release (`#392 <https://github.com/open-planning/roboplan/issues/392>`_)
* Enable constraint projection in path shortcutting (`#387 <https://github.com/open-planning/roboplan/issues/387>`_)
* Add joint limits + pullback to PositionLimit (`#378 <https://github.com/open-planning/roboplan/issues/378>`_)
* Keep exporting roboplan::tl_expected when the system tl-expected is used (`#372 <https://github.com/open-planning/roboplan/issues/372>`_)
* Use the system tl::expected when available and keep bundled copies out of include/ (`#369 <https://github.com/open-planning/roboplan/issues/369>`_)
* SimpleIK randomization should only touch joints in the group (`#366 <https://github.com/open-planning/roboplan/issues/366>`_)
* Make empty frame name mean world in CartesianPath (`#364 <https://github.com/open-planning/roboplan/issues/364>`_)
* Add attach/detach object API (`#355 <https://github.com/open-planning/roboplan/issues/355>`_)
* Fix placement locations in collision geometry methods (`#352 <https://github.com/open-planning/roboplan/issues/352>`_)
* Contributors: Andrew Hoelscher, Sebastian Castro, Tobias Fischer

0.7.0 (2026-09-19)
------------------
* Pre-0.7.0 docs and consistency passthrough (`#324 <https://github.com/open-planning/roboplan/issues/324>`_)
* Move YAML loading out of constructor (`#348 <https://github.com/open-planning/roboplan/issues/348>`_)
* Add group helpers, exercise them via new `importSrdf` (`#344 <https://github.com/open-planning/roboplan/issues/344>`_)
* Use Pinocchio 4.1, drop Humble, drop support for non-standard URDF fields (`#346 <https://github.com/open-planning/roboplan/issues/346>`_)
* Add helper function to allow all adjacent links to collide (`#342 <https://github.com/open-planning/roboplan/issues/342>`_)
* Move file I/O out of Scene constructor, support loading MJCF (`#300 <https://github.com/open-planning/roboplan/issues/300>`_)
* Add ruff check (`#336 <https://github.com/open-planning/roboplan/issues/336>`_)
* Fix dylib resolution for bindings on macOS with colcon (`#306 <https://github.com/open-planning/roboplan/issues/306>`_)
* Per package PyPi publishing and runtime path setting (`#326 <https://github.com/open-planning/roboplan/issues/326>`_)
* Rename roboplan-core's export target (`#329 <https://github.com/open-planning/roboplan/issues/329>`_)
* Utilities to filter robot model from point cloud (`#292 <https://github.com/open-planning/roboplan/issues/292>`_)
* Add toFullJointVelocities (`#297 <https://github.com/open-planning/roboplan/issues/297>`_)
* General CMake cleanup (`#319 <https://github.com/open-planning/roboplan/issues/319>`_)
* Use pixi-build to declare Conda dependencies for each package (`#301 <https://github.com/open-planning/roboplan/issues/301>`_)
* Remove cmake build-time package config hack (`#316 <https://github.com/open-planning/roboplan/issues/316>`_)
* Put the Python install logic back into its original CMake location (`#315 <https://github.com/open-planning/roboplan/issues/315>`_)
* Add `cmake-format` to pre-commit, and run it (`#317 <https://github.com/open-planning/roboplan/issues/317>`_)
* Find pinocchio package in superbuild to simplify build logic (`#314 <https://github.com/open-planning/roboplan/issues/314>`_)
* Make cmeel packages independently buildable (`#312 <https://github.com/open-planning/roboplan/issues/312>`_)
* Rename roboplan directory (`#311 <https://github.com/open-planning/roboplan/issues/311>`_)
* Migrate to SceneContext class for thread-safe operation (`#286 <https://github.com/open-planning/roboplan/issues/286>`_)
* Contributors: Erik Holum, Ezra Brooks, Sebastian Castro, Sebastian Jahr

0.6.1 (2026-08-20)
------------------
* Rename `filters` target to `roboplan_filters` (`#284 <https://github.com/open-planning/roboplan/issues/284>`_)
* Depend on typing_extensions via rosdep (`#283 <https://github.com/open-planning/roboplan/issues/283>`_)
* Contributors: Matteo Villani, Sebastian Castro

0.6.0 (2026-07-31)
------------------
* Pose constraints in RRT (`#278 <https://github.com/open-planning/roboplan/issues/278>`_)
* Improve Cartesian path planner (`#277 <https://github.com/open-planning/roboplan/issues/277>`_)
* Fix MacOS rpath issues (`#275 <https://github.com/open-planning/roboplan/issues/275>`_)
* Fix Python bindings installs for ROS + Windows (`#272 <https://github.com/open-planning/roboplan/issues/272>`_)
* Windows support through Pixi (`#271 <https://github.com/open-planning/roboplan/issues/271>`_)
* Contributors: Erik Holum, Sebastian Castro

0.5.1 (2026-07-13)
------------------
* Make nanobind-dev and python3-dev build dependencies in package.xml (`#264 <https://github.com/open-planning/roboplan/issues/264>`_)
* Fix version ranges for building wheels since Pinocchio 4.1.0 released (`#262 <https://github.com/open-planning/roboplan/issues/262>`_)
* Contributors: Sebastian Castro

0.5.0 (2026-07-07)
------------------
* Add unit tests for roboplan_simple_ik package (`#257 <https://github.com/open-planning/roboplan/issues/257>`_)
* Cartesian path planner (`#240 <https://github.com/open-planning/roboplan/issues/240>`_)
* Make `ConfigurationTask` runtime tunable and add `AccelerationLimit` (`#250 <https://github.com/open-planning/roboplan/issues/250>`_)
* Add broadphase culling to collision checking and self-collision barrier (`#254 <https://github.com/open-planning/roboplan/issues/254>`_)
* Add clang-tidy (`#182 <https://github.com/open-planning/roboplan/issues/182>`_)
* Store list of link names in group info (`#253 <https://github.com/open-planning/roboplan/issues/253>`_)
* Add RRT* and fast-return mode (`#246 <https://github.com/open-planning/roboplan/issues/246>`_)
* add base frame support to Jacobian (`#238 <https://github.com/open-planning/roboplan/issues/238>`_)
* Allow overriding joint position limits in YAML config (`#242 <https://github.com/open-planning/roboplan/issues/242>`_)
* support accel + jerk limits in urdf>=1.2  (`#235 <https://github.com/open-planning/roboplan/issues/235>`_)
* Speed up path shortcutting (`#236 <https://github.com/open-planning/roboplan/issues/236>`_)
* Speed up collision checking and RRT (`#232 <https://github.com/open-planning/roboplan/issues/232>`_)
* Minor improvements to SimpleIK and forward kinematics (`#231 <https://github.com/open-planning/roboplan/issues/231>`_)
* Scene parsing and joint configuration clamping improvements (`#228 <https://github.com/open-planning/roboplan/issues/228>`_)
* Contributors: Erik Holum, Muslim Alaran, Sebastian Castro, Sebastian Jahr

0.4.0 (2026-06-02)
------------------
* Add Ubuntu 26.04 and ROS 2 Lyrical to CI (`#215 <https://github.com/open-planning/roboplan/issues/215>`_)
* Add missing gtest and gmock deps in package.xmls (`#223 <https://github.com/open-planning/roboplan/issues/223>`_)
* Modularize Python bindings (`#221 <https://github.com/open-planning/roboplan/issues/221>`_)
* OInK self-collision barrier (`#207 <https://github.com/open-planning/roboplan/issues/207>`_)
* Use native mimic joint functionality in Pinocchio (`#214 <https://github.com/open-planning/roboplan/issues/214>`_)
* Support planar joints (`#209 <https://github.com/open-planning/roboplan/issues/209>`_)
* Add Stretch4 model (`#208 <https://github.com/open-planning/roboplan/issues/208>`_)
* Support Pinocchio 4.0 (`#205 <https://github.com/open-planning/roboplan/issues/205>`_)
* Support dual end effectors in action chunk example (`#204 <https://github.com/open-planning/roboplan/issues/204>`_)
* Support cylinder and mesh scene collision objects (`#197 <https://github.com/open-planning/roboplan/issues/197>`_)
* Add CartesianTrajectory type (`#203 <https://github.com/open-planning/roboplan/issues/203>`_)
* Fix bugs in collision object scene operations (`#193 <https://github.com/open-planning/roboplan/issues/193>`_)
* Add SE3 low-pass filter C++ library and Python bindings (`#180 <https://github.com/open-planning/roboplan/issues/180>`_)
* Contributors: Muslim Alaran, Ola Ghattas, Prajwal, Sebastian Castro

0.3.0 (2026-04-18)
------------------
* Incorporate scene and joint groups into OInK (`#177 <https://github.com/open-planning/roboplan/issues/177>`_)
* Add octree support (`#139 <https://github.com/open-planning/roboplan/issues/139>`_)
* Add console_bridge to cmake (`#172 <https://github.com/open-planning/roboplan/issues/172>`_)
* Add bisection option when checking collisions along path and optimize RRT visualization (`#164 <https://github.com/open-planning/roboplan/issues/164>`_)
* Add scene methods to get joint limit vectors (`#162 <https://github.com/open-planning/roboplan/issues/162>`_)
* Validate subgroup parsing order issues in SRDF (`#157 <https://github.com/open-planning/roboplan/issues/157>`_)
* Fix position limits oink constraint for models with continuous joints (`#147 <https://github.com/open-planning/roboplan/issues/147>`_)
* Contributors: Cihat Kurtuluş Altıparmak, Rafael A. Rojas, Sebastian Castro

0.2.0 (2026-02-16)
------------------
* Fix usage of tinyxml2 and tl_expected dependencies (`#124 <https://github.com/open-planning/roboplan/issues/124>`_)
* Optimal differential IK solver (`#110 <https://github.com/open-planning/roboplan/issues/110>`_)
* Contributors: Sebastian Castro, Sebastian Jahr

0.1.0 (2026-01-19)
------------------
* Add argument names and basic docstrings to Python bindings (`#114 <https://github.com/open-planning/roboplan/issues/114>`_)
* Improve error reporting in scene_utils map access (`#113 <https://github.com/open-planning/roboplan/issues/113>`_)
* Organize examples (`#95 <https://github.com/open-planning/roboplan/issues/95>`_)
* More consts in the Scene member accessors and python tests (`#94 <https://github.com/open-planning/roboplan/issues/94>`_)
* Add initial ReadTheDocs setup (`#90 <https://github.com/open-planning/roboplan/issues/90>`_)
* Fix applyMimics binding by copying and returning a value (`#88 <https://github.com/open-planning/roboplan/issues/88>`_)
* Allow setting collision pairs (`#85 <https://github.com/open-planning/roboplan/issues/85>`_)
* Support collision objects in scene (`#80 <https://github.com/open-planning/roboplan/issues/80>`_)
* Make example models locatable in Rviz (`#82 <https://github.com/open-planning/roboplan/issues/82>`_)
* Add basic unit test for continuous and mimic joints (`#75 <https://github.com/open-planning/roboplan/issues/75>`_)
* Support continuous joints in RRT and TOPP-RA (`#73 <https://github.com/open-planning/roboplan/issues/73>`_)
* Ensure the sampled points are actually connectable in path shortcutting (`#71 <https://github.com/open-planning/roboplan/issues/71>`_)
* Support joint groups (`#64 <https://github.com/open-planning/roboplan/issues/64>`_)
* Add Kinova + Robotiq model, initial limited support for continuous and mimic joints (`#59 <https://github.com/open-planning/roboplan/issues/59>`_)
* Reorder ament_cmake include in CMakeLists to resolve test and symlink install issues (`#63 <https://github.com/open-planning/roboplan/issues/63>`_)
* Add an example model with two fr3s (`#50 <https://github.com/open-planning/roboplan/issues/50>`_)
* Fix forward kinematics calc (`#61 <https://github.com/open-planning/roboplan/issues/61>`_)
* Create map of frame names to IDs in Scene (`#58 <https://github.com/open-planning/roboplan/issues/58>`_)
* Organize Python bindings (`#51 <https://github.com/open-planning/roboplan/issues/51>`_)
* Fix path shortcutting logic (`#46 <https://github.com/open-planning/roboplan/issues/46>`_)
* Specify acceleration and jerk limits through YAML config file (`#45 <https://github.com/open-planning/roboplan/issues/45>`_)
* TOPP-RA path parameterization (`#42 <https://github.com/open-planning/roboplan/issues/42>`_)
* Add `tl::expected` wrapping (`#36 <https://github.com/open-planning/roboplan/issues/36>`_)
* Add path shortening utils and consolidate examples (`#33 <https://github.com/open-planning/roboplan/issues/33>`_)
* Visualize RRTs with Viser (`#25 <https://github.com/open-planning/roboplan/issues/25>`_)
* Respect Joint Limits for Start and Goal Poses and Add Planning Timeout for RRT (`#23 <https://github.com/open-planning/roboplan/issues/23>`_)
* First vanilla RRT implementation with dynotree (`#16 <https://github.com/open-planning/roboplan/issues/16>`_)
* Add vanilla CMake workflow (`#12 <https://github.com/open-planning/roboplan/issues/12>`_)
* Test all active ROS distros (`#11 <https://github.com/open-planning/roboplan/issues/11>`_)
* Collision checking functionality (`#10 <https://github.com/open-planning/roboplan/issues/10>`_)
* Generate random positions from scene (`#8 <https://github.com/open-planning/roboplan/issues/8>`_)
* Move models to `roboplan_example_models` package (`#7 <https://github.com/open-planning/roboplan/issues/7>`_)
* Add basic unit testing pipeline (`#5 <https://github.com/open-planning/roboplan/issues/5>`_)
* Add simple IK solver (`#3 <https://github.com/open-planning/roboplan/issues/3>`_)
* Reorganize packages (`#2 <https://github.com/open-planning/roboplan/issues/2>`_)
* Contributors: Catarina Pires, Erik Holum, Ola Ghattas, Sebastian Castro
