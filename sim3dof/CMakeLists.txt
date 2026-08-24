add_library(deorb_sim3dof STATIC
  include/deorb/sim3dof/Sim3dof.h
  src/Sim3dof.cpp
)

add_library(deorb::sim3dof ALIAS deorb_sim3dof)

target_include_directories(deorb_sim3dof PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(deorb_sim3dof PUBLIC deorb::core)

set_target_properties(deorb_sim3dof PROPERTIES FOLDER sim3dof)
