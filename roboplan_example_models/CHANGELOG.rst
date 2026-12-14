^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package roboplan_example_models
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.9.0 (2026-12-14)
------------------
* Add NamedJointState support (`#411 <https://github.com/open-planning/roboplan/issues/411>`_)
* Contributors: Andrew Hoelscher

0.8.0 (2026-10-31)
------------------
* Add Stretch 4 PG4 gripper model  (`#374 <https://github.com/open-planning/roboplan/issues/374>`_)
* Add TIAGo Pro example model + pick example (`#365 <https://github.com/open-planning/roboplan/issues/365>`_)
* Contributors: Andrew Hoelscher, Ola Ghattas

0.7.0 (2026-09-19)
------------------
* Pre-0.7.0 docs and consistency passthrough (`#324 <https://github.com/open-planning/roboplan/issues/324>`_)
* Add ruff check (`#336 <https://github.com/open-planning/roboplan/issues/336>`_)
* Per package PyPi publishing and runtime path setting (`#326 <https://github.com/open-planning/roboplan/issues/326>`_)
* Use pixi-build to declare Conda dependencies for each package (`#301 <https://github.com/open-planning/roboplan/issues/301>`_)
* Put the Python install logic back into its original CMake location (`#315 <https://github.com/open-planning/roboplan/issues/315>`_)
* Add `cmake-format` to pre-commit, and run it (`#317 <https://github.com/open-planning/roboplan/issues/317>`_)
* Make cmeel packages independently buildable (`#312 <https://github.com/open-planning/roboplan/issues/312>`_)
* Rename roboplan directory (`#311 <https://github.com/open-planning/roboplan/issues/311>`_)
* Drop `scikit-build` in favor of direct usage of `cmeel` (`#304 <https://github.com/open-planning/roboplan/issues/304>`_)
* Constrain scope of DLL loader manipulation (`#302 <https://github.com/open-planning/roboplan/issues/302>`_)
* Create CMake superbuild to consolidate build config (`#295 <https://github.com/open-planning/roboplan/issues/295>`_)
* Contributors: Ezra Brooks, Sebastian Castro

0.6.1 (2026-08-20)
------------------
* Depend on typing_extensions via rosdep (`#283 <https://github.com/open-planning/roboplan/issues/283>`_)
* Contributors: Sebastian Castro

0.6.0 (2026-07-31)
------------------
* Fix MacOS rpath issues (`#275 <https://github.com/open-planning/roboplan/issues/275>`_)
* Fix Python bindings installs for ROS + Windows (`#272 <https://github.com/open-planning/roboplan/issues/272>`_)
* Windows support through Pixi (`#271 <https://github.com/open-planning/roboplan/issues/271>`_)
* Add mujoco_ros2_control option to Franka xacro (`#268 <https://github.com/open-planning/roboplan/issues/268>`_)
* Contributors: Erik Holum, Sebastian Castro

0.5.1 (2026-07-13)
------------------
* Make nanobind-dev and python3-dev build dependencies in package.xml (`#264 <https://github.com/open-planning/roboplan/issues/264>`_)
* Contributors: Sebastian Castro

0.5.0 (2026-07-07)
------------------
* Add pixi Support for osx-arm64 and missing docs pages (`#248 <https://github.com/open-planning/roboplan/issues/248>`_)
* Make `ConfigurationTask` runtime tunable and add `AccelerationLimit` (`#250 <https://github.com/open-planning/roboplan/issues/250>`_)
* Add clang-tidy (`#182 <https://github.com/open-planning/roboplan/issues/182>`_)
* Store list of link names in group info (`#253 <https://github.com/open-planning/roboplan/issues/253>`_)
* Add Reachback mobile manipulator model (`#227 <https://github.com/open-planning/roboplan/issues/227>`_)
* Contributors: Erik Holum, Sebastian Castro, Sebastian Jahr, Stephanie Eng

0.4.0 (2026-06-02)
------------------
* Modularize Python bindings (`#221 <https://github.com/open-planning/roboplan/issues/221>`_)
* Use native mimic joint functionality in Pinocchio (`#214 <https://github.com/open-planning/roboplan/issues/214>`_)
* Support planar joints (`#209 <https://github.com/open-planning/roboplan/issues/209>`_)
* Add Stretch4 model (`#208 <https://github.com/open-planning/roboplan/issues/208>`_)
* Contributors: Ola Ghattas, Sebastian Castro

0.3.0 (2026-04-18)
------------------
* Add octree support (`#139 <https://github.com/open-planning/roboplan/issues/139>`_)
* Add scene methods to get joint limit vectors (`#162 <https://github.com/open-planning/roboplan/issues/162>`_)
* Contributors: Cihat Kurtuluş Altıparmak, Sebastian Castro

0.2.0 (2026-02-16)
------------------

0.1.0 (2026-01-19)
------------------
* CMake and example model path fixes for conda-forge building (`#112 <https://github.com/open-planning/roboplan/issues/112>`_)
* Add SO-101 arm model (`#106 <https://github.com/open-planning/roboplan/issues/106>`_)
* Organize examples (`#95 <https://github.com/open-planning/roboplan/issues/95>`_)
* Add initial ReadTheDocs setup (`#90 <https://github.com/open-planning/roboplan/issues/90>`_)
* Support collision objects in scene (`#80 <https://github.com/open-planning/roboplan/issues/80>`_)
* Add ros2_control tags to Franka xacro (`#84 <https://github.com/open-planning/roboplan/issues/84>`_)
* Make example models locatable in Rviz (`#82 <https://github.com/open-planning/roboplan/issues/82>`_)
* Support joint groups (`#64 <https://github.com/open-planning/roboplan/issues/64>`_)
* Add Kinova + Robotiq model, initial limited support for continuous and mimic joints (`#59 <https://github.com/open-planning/roboplan/issues/59>`_)
* Reorder ament_cmake include in CMakeLists to resolve test and symlink install issues (`#63 <https://github.com/open-planning/roboplan/issues/63>`_)
* Add an example model with two fr3s (`#50 <https://github.com/open-planning/roboplan/issues/50>`_)
* Organize Python bindings (`#51 <https://github.com/open-planning/roboplan/issues/51>`_)
* Specify acceleration and jerk limits through YAML config file (`#45 <https://github.com/open-planning/roboplan/issues/45>`_)
* Add Franka model and examples (`#34 <https://github.com/open-planning/roboplan/issues/34>`_)
* Add vanilla CMake workflow (`#12 <https://github.com/open-planning/roboplan/issues/12>`_)
* Test all active ROS distros (`#11 <https://github.com/open-planning/roboplan/issues/11>`_)
* Move models to `roboplan_example_models` package (`#7 <https://github.com/open-planning/roboplan/issues/7>`_)
* Contributors: Erik Holum, Sebastian Castro
