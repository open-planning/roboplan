cmake_minimum_required(VERSION 3.22)
project(roboplan_superbuild)

# Superbuild: configures every RoboPlan package in one tree, so
# build/install/test run once instead of once per package. Driven by
# pyproject.toml and scripts/build_cmake.bash. See CMakePresets.json for
# compiler/linker/build-cache settings.
#
# Not at repo root on purpose: colcon would identify a bare CMakeLists.txt there
# as its own "cmake" package and stop recursing, hiding the real ament packages
# underneath. This dir has its own COLCON_IGNORE instead.
#
# Each package below is also an independent project resolving siblings via
# find_package(<name> REQUIRED), so it stays buildable standalone (colcon,
# conda-forge, its own wheel). In this tree those calls are skipped: each
# package guards its find_package() with `if(NOT TARGET <alias>)`, and the
# aliases already exist from the earlier add_subdirectory() calls.
get_filename_component(ROBOPLAN_REPOSITORY_ROOT
                       "${CMAKE_CURRENT_SOURCE_DIR}/.." ABSOLUTE)

option(ROBOPLAN_BUILD_EXAMPLES "Build the RoboPlan examples" ON)

# compile_commands.json export and colored diagnostics live in
# CMakePresets.json, not here: configure with --preset default (or pixi).

# Declared before any add_subdirectory() so the value applies everywhere: each
# package's own option() of the same name is a no-op once this one has already
# set it.
option(BUILD_TESTING "Build the RoboPlan C++ unit tests" ON)
option(BUILD_PYTHON_BINDINGS "Build the RoboPlan Python bindings" ON)

# Same default as standalone: off on Windows (build-tree DLL search path).
# Cross-package imports resolve via each package staging its extension into
# pystage/, not a real install.
if(WIN32)
  set(_generate_stubs_default OFF)
else()
  set(_generate_stubs_default ON)
endif()
option(GENERATE_PYTHON_STUBS "Generate .pyi stubs for the Python bindings"
       ${_generate_stubs_default})

if(BUILD_TESTING)
  enable_testing()
endif()

# Windows has no RPATH, so build-tree executables (including the C++ tests) only
# find their DLLs if they sit in the same directory.
if(WIN32)
  set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")
endif()

# Find pinocchio here, before any add_subdirectory(), so the side effects of its
# config file reach every package to be consistent with the standalone builds.
# That includes its IMPORTED targets: pinocchio's interface references
# coal::coal via $<TARGET_PROPERTY:...>, which CMake resolves in the consuming
# target's directory, so coal::coal must be visible to every sibling package.
find_package(pinocchio 4.1.0 REQUIRED)
# Likewise tl::expected, which roboplan::roboplan links publicly when a system
# copy is found (roboplan_core falls back to its bundled header otherwise).
find_package(tl-expected QUIET)

add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_common"
                 "roboplan_common")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_example_models"
                 "roboplan_example_models")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_core" "roboplan_core")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_simple_ik"
                 "roboplan_simple_ik")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_oink" "roboplan_oink")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_rrt" "roboplan_rrt")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_toppra"
                 "roboplan_toppra")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_ruckig"
                 "roboplan_ruckig")
add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_cartesian_planning"
                 "roboplan_cartesian_planning")
if(ROBOPLAN_BUILD_EXAMPLES)
  add_subdirectory("${ROBOPLAN_REPOSITORY_ROOT}/roboplan_examples"
                   "roboplan_examples")
endif()
