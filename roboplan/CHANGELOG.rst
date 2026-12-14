^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package roboplan
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.9.0 (2026-12-14)
------------------

0.8.0 (2026-10-31)
------------------

0.7.0 (2026-09-19)
------------------
* Fix metapackage builds with colcon symlink install (`#334 <https://github.com/open-planning/roboplan/issues/334>`_)
* Use pixi-build to declare Conda dependencies for each package (`#301 <https://github.com/open-planning/roboplan/issues/301>`_)
* Make cmeel packages independently buildable (`#312 <https://github.com/open-planning/roboplan/issues/312>`_)
* Drop `scikit-build` in favor of direct usage of `cmeel` (`#304 <https://github.com/open-planning/roboplan/issues/304>`_)
* Constrain scope of DLL loader manipulation (`#302 <https://github.com/open-planning/roboplan/issues/302>`_)
* Create CMake superbuild to consolidate build config (`#295 <https://github.com/open-planning/roboplan/issues/295>`_)
* The former `roboplan` package was renamed to `roboplan_core`; this is a new metapackage.
* Contributors: Ezra Brooks, Sebastian Castro
