cmake_minimum_required(VERSION 3.22)
project(roboplan_ruckig VERSION 0.9.0)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang" AND CMAKE_CXX_COMPILER_FRONTEND_VARIANT
                                             STREQUAL "MSVC")
  # clang-cl remaps plain -Wall to MSVC /Wall (clang's -Weverything); use the
  # /clang: prefix to pass the GNU-style flags through unchanged.
  add_compile_options(/clang:-Wall /clang:-Wextra /clang:-Wpedantic)
elseif(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Windows: auto-export all symbols so DLLs get import libraries.
if(WIN32)
  set(CMAKE_WINDOWS_EXPORT_ALL_SYMBOLS ON)
endif()

# Find dependencies.
if(NOT TARGET roboplan::roboplan)
  find_package(roboplan_core REQUIRED)
endif()

# Ament CMake is not immediately required, but we include it at the top so that
# if it is found we can use it in build testing before requiring a
# find_package(ament_cmake_test REQUIRED). Otherwise this can cause infinite
# recursion issues with symlink installs.
find_package(ament_cmake QUIET)

# If ruckig is not found, fetch it from GitHub.
include(FetchContent)
find_package(ruckig QUIET)
if(ruckig_FOUND)
  message(STATUS "Found installed ruckig ${ruckig_VERSION}.")
else()
  message(STATUS "ruckig not found. Fetching from GitHub...")
  set(BUILD_EXAMPLES
      OFF
      CACHE BOOL "Disable ruckig examples" FORCE)
  set(BUILD_TESTS
      OFF
      CACHE BOOL "Disable ruckig tests" FORCE)
  set(BUILD_PYTHON_MODULE
      OFF
      CACHE BOOL "Disable ruckig Python module" FORCE)
  set(BUILD_CLOUD_CLIENT
      OFF
      CACHE BOOL "Disable ruckig cloud client" FORCE)
  set(CMAKE_POSITION_INDEPENDENT_CODE ON)
  FetchContent_Declare(
    ruckig
    GIT_REPOSITORY https://github.com/pantor/ruckig.git
    GIT_TAG v0.15.3
    GIT_SHALLOW TRUE)
  if(DEFINED CACHE{BUILD_TESTING})
    set(roboplan_prev_build_testing "$CACHE{BUILD_TESTING}")
  else()
    set(roboplan_prev_build_testing ON)
  endif()
  if(DEFINED CACHE{BUILD_SHARED_LIBS})
    set(roboplan_prev_build_shared_libs "$CACHE{BUILD_SHARED_LIBS}")
    set(roboplan_had_build_shared_libs TRUE)
  else()
    set(roboplan_had_build_shared_libs FALSE)
  endif()
  set(BUILD_SHARED_LIBS
      OFF
      CACHE BOOL "Build ruckig statically when fetched" FORCE)
  FetchContent_MakeAvailable(ruckig)
  if(roboplan_had_build_shared_libs)
    set(BUILD_SHARED_LIBS
        "${roboplan_prev_build_shared_libs}"
        CACHE BOOL "" FORCE)
  else()
    unset(BUILD_SHARED_LIBS CACHE)
  endif()
  set(BUILD_TESTING
      "${roboplan_prev_build_testing}"
      CACHE BOOL "" FORCE)

  # ruckig creates non-namespaced targets when built via FetchContent.
  if(TARGET ruckig AND NOT TARGET ruckig::ruckig)
    add_library(ruckig::ruckig ALIAS ruckig)
  endif()
endif()

# Add libraries
add_library(roboplan_ruckig SHARED src/ruckig.cpp)
target_include_directories(
  roboplan_ruckig PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
                         $<INSTALL_INTERFACE:include>)
# ruckig is linked PRIVATE: it is hidden behind PIMPL and must not leak into the
# exported link interface.
target_link_libraries(
  roboplan_ruckig
  PUBLIC roboplan::roboplan
  PRIVATE ruckig::ruckig)
set_property(TARGET roboplan_ruckig PROPERTY CXX_STANDARD 20)
# Alias so this works via add_subdirectory() too, not just installed
# find_package().
add_library(roboplan_ruckig::roboplan_ruckig ALIAS roboplan_ruckig)

install(
  TARGETS roboplan_ruckig
  EXPORT roboplan_ruckig-targets
  LIBRARY DESTINATION lib
  INCLUDES
  DESTINATION include)

# Install headers
install(DIRECTORY include/ DESTINATION include)

# Generate the package configuration file
configure_file("cmake/roboplan_ruckigConfig.cmake.in"
               "${CMAKE_CURRENT_BINARY_DIR}/roboplan_ruckigConfig.cmake" @ONLY)

# Create and install the configuration files
include(CMakePackageConfigHelpers)
configure_package_config_file(
  cmake/roboplan_ruckigConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/roboplan_ruckigConfig.cmake
  INSTALL_DESTINATION lib/cmake/roboplan_ruckig)
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/roboplan_ruckigConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY AnyNewerVersion)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/roboplan_ruckigConfig.cmake"
              "${CMAKE_CURRENT_BINARY_DIR}/roboplan_ruckigConfigVersion.cmake"
        DESTINATION "lib/cmake/roboplan_ruckig")

# Install the headers and targets
install(DIRECTORY include/roboplan_ruckig DESTINATION lib/cmake/)

install(
  EXPORT roboplan_ruckig-targets
  FILE roboplan_ruckigTargets.cmake
  NAMESPACE roboplan_ruckig::
  DESTINATION lib/cmake/roboplan_ruckig)

# Add the unit tests, if enabled.
option(BUILD_TESTING "" ON)
if(BUILD_TESTING)
  enable_testing()
  add_subdirectory(test)
endif()

# Build the Python bindings by default (for the cmeel wheel, colcon, and pixi).
# Override with -DBUILD_PYTHON_BINDINGS=OFF for a pure C++ build.
option(BUILD_PYTHON_BINDINGS "Build the roboplan_ruckig Python bindings" ON)
if(BUILD_PYTHON_BINDINGS)
  add_subdirectory(bindings)
endif()

# If ament_cmake is detected, export the package to be visible in ROS 2.
if(ament_cmake_FOUND)
  message(STATUS "ament_cmake found. Exporting for ROS 2.")
  ament_package()
endif()
