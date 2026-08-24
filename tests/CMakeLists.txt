add_executable(deorb_tests
  TestFramework.h
  TestMain.cpp
  NavTests.cpp
  VehicleProfileTests.cpp
)

target_include_directories(deorb_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(deorb_tests PRIVATE deorb::core)

set_target_properties(deorb_tests PROPERTIES FOLDER tests)

add_test(NAME core COMMAND deorb_tests)
