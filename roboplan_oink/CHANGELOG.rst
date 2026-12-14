^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package roboplan_oink
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.9.0 (2026-12-14)
------------------
* Bump ProxSuite to 0.8.4 (`#405 <https://github.com/open-planning/roboplan/issues/405>`_)
* Remove hpp-fcl backwards compatibility includes/imports (`#418 <https://github.com/open-planning/roboplan/issues/418>`_)
* Add SceneContext::computeDistanceJacobian and use it in OInK (`#408 <https://github.com/open-planning/roboplan/issues/408>`_)
* Singularity threshold in OInK FrameTask and tune example defaults (`#401 <https://github.com/open-planning/roboplan/issues/401>`_)
* Add Scene::removeGroup (`#400 <https://github.com/open-planning/roboplan/issues/400>`_)
* Do not copy in Scene::getJointInfo() and Scene::getJointGroupInfo() (`#395 <https://github.com/open-planning/roboplan/issues/395>`_)
* Contributors: Laiba Zahid, Sebastian Castro, Sebastian Jahr

0.8.0 (2026-10-31)
------------------
* Repo passthrough before 0.8.0 release (`#392 <https://github.com/open-planning/roboplan/issues/392>`_)
* Depend on libcereal-dev in OInK (`#391 <https://github.com/open-planning/roboplan/issues/391>`_)
* Upgrade to ProxSuite 0.8 (`#386 <https://github.com/open-planning/roboplan/issues/386>`_)
* Add joint limits + pullback to PositionLimit (`#378 <https://github.com/open-planning/roboplan/issues/378>`_)
* Bind refreshContext; remove scene argument (`#379 <https://github.com/open-planning/roboplan/issues/379>`_)
* Iterative interface for OInK (`#371 <https://github.com/open-planning/roboplan/issues/371>`_)
* Change OInK to solve cascade of QPs + add Relative pose constraint (`#363 <https://github.com/open-planning/roboplan/issues/363>`_)
* Contributors: Andrew Hoelscher, Sebastian Castro

0.7.0 (2026-09-19)
------------------
* Pre-0.7.0 docs and consistency passthrough (`#324 <https://github.com/open-planning/roboplan/issues/324>`_)
* Move YAML loading out of constructor (`#348 <https://github.com/open-planning/roboplan/issues/348>`_)
* Add group helpers, exercise them via new `importSrdf` (`#344 <https://github.com/open-planning/roboplan/issues/344>`_)
* Move file I/O out of Scene constructor, support loading MJCF (`#300 <https://github.com/open-planning/roboplan/issues/300>`_)
* Add ruff check (`#336 <https://github.com/open-planning/roboplan/issues/336>`_)
* Fix dylib resolution for bindings on macOS with colcon (`#306 <https://github.com/open-planning/roboplan/issues/306>`_)
* Per package PyPi publishing and runtime path setting (`#326 <https://github.com/open-planning/roboplan/issues/326>`_)
* Rename roboplan-core's export target (`#329 <https://github.com/open-planning/roboplan/issues/329>`_)
* General CMake cleanup (`#319 <https://github.com/open-planning/roboplan/issues/319>`_)
* Use pixi-build to declare Conda dependencies for each package (`#301 <https://github.com/open-planning/roboplan/issues/301>`_)
* Remove cmake build-time package config hack (`#316 <https://github.com/open-planning/roboplan/issues/316>`_)
* Put the Python install logic back into its original CMake location (`#315 <https://github.com/open-planning/roboplan/issues/315>`_)
* Add Pixi ROS targets and CI (`#308 <https://github.com/open-planning/roboplan/issues/308>`_)
* Add `cmake-format` to pre-commit, and run it (`#317 <https://github.com/open-planning/roboplan/issues/317>`_)
* Make cmeel packages independently buildable (`#312 <https://github.com/open-planning/roboplan/issues/312>`_)
* Drop `scikit-build` in favor of direct usage of `cmeel` (`#304 <https://github.com/open-planning/roboplan/issues/304>`_)
* Constrain scope of DLL loader manipulation (`#302 <https://github.com/open-planning/roboplan/issues/302>`_)
* Create CMake superbuild to consolidate build config (`#295 <https://github.com/open-planning/roboplan/issues/295>`_)
* Migrate to SceneContext class for thread-safe operation (`#286 <https://github.com/open-planning/roboplan/issues/286>`_)
* Contributors: Erik Holum, Ezra Brooks, Sebastian Castro

0.6.1 (2026-08-20)
------------------
* Optionally brake to target in OInK acceleration limit (`#290 <https://github.com/open-planning/roboplan/issues/290>`_)
* Fix OInK position barrier Jacobian (`#288 <https://github.com/open-planning/roboplan/issues/288>`_)
* fix missing braces warnings (`#282 <https://github.com/open-planning/roboplan/issues/282>`_)
* Depend on typing_extensions via rosdep (`#283 <https://github.com/open-planning/roboplan/issues/283>`_)
* Contributors: Matteo Villani, Sebastian Castro

0.6.0 (2026-07-31)
------------------
* Improve OInK build times (`#273 <https://github.com/open-planning/roboplan/issues/273>`_)
* Fix MacOS rpath issues (`#275 <https://github.com/open-planning/roboplan/issues/275>`_)
* Fix Python bindings installs for ROS + Windows (`#272 <https://github.com/open-planning/roboplan/issues/272>`_)
* Windows support through Pixi (`#271 <https://github.com/open-planning/roboplan/issues/271>`_)
* Switch OInK backend from OSQP to ProxQP (`#259 <https://github.com/open-planning/roboplan/issues/259>`_)
  Co-authored-by: Sebastian Castro <sebas.a.castro@gmail.com>
* Fixes for new Ubuntu 26.04 ROS Rolling docker (`#269 <https://github.com/open-planning/roboplan/issues/269>`_)
* Contributors: Erik Holum, Sebastian Castro, Sebastian Jahr

0.5.1 (2026-07-13)
------------------
* Make nanobind-dev and python3-dev build dependencies in package.xml (`#264 <https://github.com/open-planning/roboplan/issues/264>`_)
* Contributors: Sebastian Castro

0.5.0 (2026-07-07)
------------------
* Fix OInK instability with failures to converge (`#256 <https://github.com/open-planning/roboplan/issues/256>`_)
* Cartesian path planner (`#240 <https://github.com/open-planning/roboplan/issues/240>`_)
* Make `ConfigurationTask` runtime tunable and add `AccelerationLimit` (`#250 <https://github.com/open-planning/roboplan/issues/250>`_)
* Add broadphase culling to collision checking and self-collision barrier (`#254 <https://github.com/open-planning/roboplan/issues/254>`_)
* Add clang-tidy (`#182 <https://github.com/open-planning/roboplan/issues/182>`_)
* add base frame support to Jacobian (`#238 <https://github.com/open-planning/roboplan/issues/238>`_)
* Contributors: Muslim Alaran, Sebastian Castro, Sebastian Jahr

0.4.0 (2026-06-02)
------------------
* Fix failing OInK test due to dimension mismatch (`#225 <https://github.com/open-planning/roboplan/issues/225>`_)
* Add Ubuntu 26.04 and ROS 2 Lyrical to CI (`#215 <https://github.com/open-planning/roboplan/issues/215>`_)
* Add missing gtest and gmock deps in package.xmls (`#223 <https://github.com/open-planning/roboplan/issues/223>`_)
* Modularize Python bindings (`#221 <https://github.com/open-planning/roboplan/issues/221>`_)
* OInK self-collision barrier (`#207 <https://github.com/open-planning/roboplan/issues/207>`_)
* Support priorities and nullspace projection in OInK tasks (`#206 <https://github.com/open-planning/roboplan/issues/206>`_)
* Support planar joints (`#209 <https://github.com/open-planning/roboplan/issues/209>`_)
* Contributors: Ola Ghattas, Sebastian Castro

0.3.0 (2026-04-18)
------------------
* Incorporate scene and joint groups into OInK (`#177 <https://github.com/open-planning/roboplan/issues/177>`_)
* Switch to OSQP v0.6.3 for OInK (`#176 <https://github.com/open-planning/roboplan/issues/176>`_)
* Get toppra from binaries or FetchContent (`#174 <https://github.com/open-planning/roboplan/issues/174>`_)
* [oink] Control Barrier Functions (`#122 <https://github.com/open-planning/roboplan/issues/122>`_)
* Add scene methods to get joint limit vectors (`#162 <https://github.com/open-planning/roboplan/issues/162>`_)
* Fix position limits oink constraint for models with continuous joints (`#147 <https://github.com/open-planning/roboplan/issues/147>`_)
* Ensure oink tests run in all workflows (`#145 <https://github.com/open-planning/roboplan/issues/145>`_)
* Simplify oink frame task and use model joint limits for velocity constraints (`#143 <https://github.com/open-planning/roboplan/issues/143>`_)
* Fix roboplan_oink OSQP dependency resolution (`#141 <https://github.com/open-planning/roboplan/issues/141>`_)
* Contributors: Sebastian Castro, Sebastian Jahr, Zhengyang Kris Weng

0.2.0 (2026-02-16)
------------------
* Expose oink solver regularization as argument (`#136 <https://github.com/open-planning/roboplan/issues/136>`_)
* Simplify FrameTask interface and allow modifying target transforms at runtime (`#131 <https://github.com/open-planning/roboplan/issues/131>`_)
* Remove lambdas from oink python bindings and use Eigen::Ref (`#119 <https://github.com/open-planning/roboplan/issues/119>`_)
* Optimal differential IK solver (`#110 <https://github.com/open-planning/roboplan/issues/110>`_)
* Contributors: Sebastian Castro, Sebastian Jahr
