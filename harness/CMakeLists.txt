# Batch test rig. Nothing here needs Orbiter or a graphics client: everything
# it exercises lives in core/ and sim3dof/.

add_executable(deorb_report src/ProfileReport.cpp)
target_link_libraries(deorb_report PRIVATE deorb::core)
set_target_properties(deorb_report PROPERTIES FOLDER harness)
