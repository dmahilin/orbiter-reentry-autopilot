add_executable(deorb_tests
  TestFramework.h
  TestMain.cpp
  NavTests.cpp
  VehicleProfileTests.cpp
  DeltaGliderProfileTests.cpp
  DragProfileTests.cpp
  KeplerTests.cpp
  RunwayTests.cpp
  ApproachSelectorTests.cpp
  TerminalTests.cpp
  DeorbitTests.cpp
  Sim3dofTests.cpp
  SiteChoiceTests.cpp
  ConstraintTests.cpp
  FlightPlanTests.cpp
  TerminalChainTests.cpp
  EntryChainTests.cpp
  PlannerTests.cpp
  CaptureZoneTests.cpp
  RouteBuilderTests.cpp
  RouteEnergyTests.cpp
  RouteTrackerTests.cpp
  LateralCorridorTests.cpp
)

target_include_directories(deorb_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(deorb_tests PRIVATE deorb::core deorb::sim3dof)

# The shipped profile is test data, so the tests read the real file rather than
# a copy that can drift away from it.
target_compile_definitions(deorb_tests PRIVATE
  DEORB_DELTAGLIDER_PROFILE="${CMAKE_SOURCE_DIR}/config/vehicles/DeltaGlider.cfg"
  DEORB_EARTH_ATMOSPHERE="${CMAKE_SOURCE_DIR}/config/planets/Earth.atm"
)

set_target_properties(deorb_tests PROPERTIES FOLDER tests)

add_test(NAME core COMMAND deorb_tests)
