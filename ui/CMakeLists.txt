add_library(deorb_ui STATIC
  include/deorb/ui/ReentryMFD.h
  src/ReentryMFD.cpp
)

add_library(deorb::ui ALIAS deorb_ui)

target_include_directories(deorb_ui PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(deorb_ui PUBLIC deorb::core deorb::adapter Orbiter::SDK)

set_target_properties(deorb_ui PROPERTIES FOLDER ui)
