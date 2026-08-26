add_library(deorb_adapter STATIC
  include/deorb/adapter/AeroCheck.h
  include/deorb/adapter/Effectors.h
  include/deorb/adapter/FlightRecorder.h
  include/deorb/adapter/Install.h
  include/deorb/adapter/OrbiterAdapter.h
  include/deorb/adapter/System.h
  src/AeroCheck.cpp
  src/Effectors.cpp
  src/RcsCheck.cpp
  src/FlightRecorder.cpp
  src/Install.cpp
  src/OrbiterAdapter.cpp
  src/System.cpp
)

add_library(deorb::adapter ALIAS deorb_adapter)

target_include_directories(deorb_adapter PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_link_libraries(deorb_adapter PUBLIC deorb::core Orbiter::SDK)

set_target_properties(deorb_adapter PROPERTIES FOLDER adapter)
