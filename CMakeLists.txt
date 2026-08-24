cmake_minimum_required(VERSION 3.19)

project(DeorbMFD
  VERSION 0.1.0
  DESCRIPTION "Reentry autopilot and MFD mode for Orbiter 2024"
  LANGUAGES CXX
)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

list(APPEND CMAKE_MODULE_PATH ${CMAKE_CURRENT_SOURCE_DIR}/cmake)

option(DEORB_BUILD_MODULE "Build the Orbiter plugin (needs the Orbiter SDK, 32-bit)" ON)
option(DEORB_BUILD_SIM3DOF "Build the standalone 3-DOF trajectory model" ON)
option(DEORB_BUILD_HARNESS "Build the batch test harness tools" ON)
option(DEORB_BUILD_TESTS "Build core unit tests" ON)

# The shipped Orbitersdk.lib is built against the dynamic release CRT and there
# is no debug variant in the distribution, so every configuration including
# Debug must link /MD. Anything else fails with LNK2038 on _ITERATOR_DEBUG_LEVEL
# and RuntimeLibrary. Orbiter ships msvcp140.dll and vcruntime140.dll in its own
# directory, so this adds no dependency a user has to install.
set(CMAKE_MSVC_RUNTIME_LIBRARY "MultiThreadedDLL")

if(MSVC)
  add_compile_options(/W4 /permissive- /MP)
  add_compile_definitions(_CRT_SECURE_NO_WARNINGS NOMINMAX WIN32_LEAN_AND_MEAN)
endif()

# core/ is platform independent and always built.
add_subdirectory(core)

if(DEORB_BUILD_SIM3DOF)
  add_subdirectory(sim3dof)
endif()

if(DEORB_BUILD_HARNESS)
  if(NOT DEORB_BUILD_SIM3DOF)
    message(FATAL_ERROR "DEORB_BUILD_HARNESS needs DEORB_BUILD_SIM3DOF")
  endif()
  add_subdirectory(harness)
endif()

if(DEORB_BUILD_TESTS)
  enable_testing()
  add_subdirectory(tests)
endif()

if(DEORB_BUILD_MODULE)
  find_package(Orbiter REQUIRED)
  add_subdirectory(adapter)
  add_subdirectory(ui)
  add_subdirectory(module)
endif()

message(STATUS "DeorbMFD ${PROJECT_VERSION}")
message(STATUS "  Orbiter module : ${DEORB_BUILD_MODULE}")
message(STATUS "  3-DOF model    : ${DEORB_BUILD_SIM3DOF}")
message(STATUS "  Unit tests     : ${DEORB_BUILD_TESTS}")
message(STATUS "  Harness        : ${DEORB_BUILD_HARNESS}")
