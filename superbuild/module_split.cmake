# Configure-time checks that the packages keep the split described in
# docs/source/design/architecture.rst. They read the link properties CMake
# recorded for each library, so they need every package's targets in one tree.

# Fails configuration if `target`'s `property` (LINK_LIBRARIES for everything
# the target links, INTERFACE_LINK_LIBRARIES for what it exports) contains any
# of the remaining arguments. Aliases are resolved on both sides.
function(roboplan_forbid_links target property)
  get_target_property(_links ${target} ${property})
  if(NOT _links)
    return()
  endif()
  set(_forbidden)
  foreach(_name IN LISTS ARGN)
    if(TARGET ${_name})
      get_target_property(_aliased ${_name} ALIASED_TARGET)
      if(_aliased)
        set(_name ${_aliased})
      endif()
    endif()
    list(APPEND _forbidden ${_name})
  endforeach()
  foreach(_link IN LISTS _links)
    if(TARGET ${_link})
      get_target_property(_aliased ${_link} ALIASED_TARGET)
      if(_aliased)
        set(_link ${_aliased})
      endif()
    endif()
    if(_link IN_LIST _forbidden)
      message(SEND_ERROR "${target} must not have ${_link} in ${property}; "
                         "see docs/source/design/architecture.rst")
    endif()
  endforeach()
endfunction()

set(_algorithms roboplan_simple_ik roboplan_oink roboplan_rrt roboplan_toppra
                roboplan_cartesian_planning)

# The core package is the base layer.
roboplan_forbid_links(roboplan LINK_LIBRARIES ${_algorithms})

# Algorithm packages are independent; only Cartesian planning composes others,
# and only OInK and TOPP-RA.
foreach(_algorithm roboplan_simple_ik roboplan_oink roboplan_rrt
                   roboplan_toppra)
  roboplan_forbid_links(${_algorithm} LINK_LIBRARIES ${_algorithms})
endforeach()
roboplan_forbid_links(roboplan_cartesian_planning LINK_LIBRARIES
                      roboplan_simple_ik roboplan_rrt)

# Middleware wrappers live in the roboplan-ros repository.
foreach(_library roboplan ${_algorithms})
  roboplan_forbid_links(${_library} LINK_LIBRARIES rclcpp::rclcpp)
endforeach()

# Private solver dependencies must not be exported.
roboplan_forbid_links(roboplan_oink INTERFACE_LINK_LIBRARIES
                      proxsuite::proxsuite)
roboplan_forbid_links(roboplan_rrt INTERFACE_LINK_LIBRARIES
                      nanoflann::nanoflann)
