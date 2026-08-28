# The plugin itself. Everything above is a static library so the same code can
# be exercised from the harness and the unit tests.

add_library(DeorbMFD SHARED
  src/Module.cpp
  src/DeorbMFD.rc
)

target_link_libraries(DeorbMFD PRIVATE
  deorb::core
  deorb::adapter
  deorb::ui
  Orbiter::SDK
)

set_target_properties(DeorbMFD PROPERTIES
  FOLDER module
  PREFIX ""
  OUTPUT_NAME "DeorbMFD"
)

# Orbiter loads plugins from Modules/Plugin. Writing straight there removes a
# manual copy step from every test run.
foreach(cfg IN ITEMS DEBUG RELEASE RELWITHDEBINFO MINSIZEREL)
  set_target_properties(DeorbMFD PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY_${cfg} "${Orbiter_ROOT_DIR}/Modules/Plugin"
  )
endforeach()

# Vehicle profiles live next to the simulator, not next to the DLL, because
# users are expected to add their own. Copying on every build keeps the
# installed copy from drifting away from the repository during development.
file(GLOB DEORB_VEHICLE_PROFILES "${CMAKE_SOURCE_DIR}/config/vehicles/*.cfg")
add_custom_command(TARGET DeorbMFD POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory "${Orbiter_ROOT_DIR}/Config/DeorbMFD"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DEORB_VEHICLE_PROFILES}
          "${Orbiter_ROOT_DIR}/Config/DeorbMFD"
  COMMENT "Installing vehicle profiles into ${Orbiter_ROOT_DIR}/Config/DeorbMFD"
  VERBATIM
)

# The landing site choice, installed as an EXAMPLE and never as the file itself.
#
# site.json is the user's, and copying over it on every build would delete the
# choice they just made. So the example is refreshed and site.json is left
# alone; with no site.json at all the autopilot behaves as it always has.
add_custom_command(TARGET DeorbMFD POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E copy_if_different
          "${CMAKE_SOURCE_DIR}/config/site.example.json"
          "${Orbiter_ROOT_DIR}/Config/DeorbMFD"
  COMMENT "Installing the landing site example"
  VERBATIM
)

# Scenarios ship with the module. Release principle three is a result within
# five minutes of install, and that is not possible if the user has to build a
# starting state themselves.
file(GLOB DEORB_SCENARIOS "${CMAKE_SOURCE_DIR}/scenarios/DeorbMFD/*.scn")
add_custom_command(TARGET DeorbMFD POST_BUILD
  COMMAND ${CMAKE_COMMAND} -E make_directory "${Orbiter_ROOT_DIR}/Scenarios/DeorbMFD"
  COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DEORB_SCENARIOS}
          "${Orbiter_ROOT_DIR}/Scenarios/DeorbMFD"
  COMMENT "Installing scenarios into ${Orbiter_ROOT_DIR}/Scenarios/DeorbMFD"
  VERBATIM
)
