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
