# Batch test rig. Nothing here needs Orbiter or a graphics client: everything
# it exercises lives in core/ and sim3dof/.

add_executable(deorb_report src/ProfileReport.cpp)
target_link_libraries(deorb_report PRIVATE deorb::core)
set_target_properties(deorb_report PROPERTIES FOLDER harness)

add_executable(deorb_entrysim src/EntrySim.cpp)
target_link_libraries(deorb_entrysim PRIVATE deorb::core deorb::sim3dof)
set_target_properties(deorb_entrysim PROPERTIES FOLDER harness)

add_executable(deorb_plan src/PlanReport.cpp)
target_link_libraries(deorb_plan PRIVATE deorb::core)
set_target_properties(deorb_plan PROPERTIES FOLDER harness)

add_executable(deorb_zone src/ZoneReport.cpp)
target_link_libraries(deorb_zone PRIVATE deorb::core)
set_target_properties(deorb_zone PROPERTIES FOLDER harness)

add_executable(deorb_route src/RouteReport.cpp)
target_link_libraries(deorb_route PRIVATE deorb::core)
set_target_properties(deorb_route PROPERTIES FOLDER harness)

add_executable(deorb_probe src/DeorbitProbe.cpp)
target_link_libraries(deorb_probe PRIVATE deorb::core)
set_target_properties(deorb_probe PROPERTIES FOLDER harness)
