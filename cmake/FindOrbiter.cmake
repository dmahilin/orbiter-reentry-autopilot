# Locates an Orbiter 2024 installation and exposes it as the imported target
# Orbiter::SDK.
#
# Search order for the installation root:
#   1. the ORBITER_ROOT CMake cache variable
#   2. the ORBITER_ROOT environment variable
#   3. a short list of conventional install locations
#
# Orbiter 2024 ships 32-bit binaries. Linking a 64-bit module against them
# fails with unresolved externals rather than an architecture error, so the
# architecture is checked here where the message can still be useful.

set(ORBITER_ROOT "" CACHE PATH "Root directory of the Orbiter installation")

set(_orbiter_hints
  ${ORBITER_ROOT}
  $ENV{ORBITER_ROOT}
  C:/Orbiter2024
  C:/Orbiter
  "C:/Program Files/Orbiter"
)

find_path(Orbiter_INCLUDE_DIR
  NAMES Orbitersdk.h OrbiterAPI.h
  HINTS ${_orbiter_hints}
  PATH_SUFFIXES Orbitersdk/include
  NO_DEFAULT_PATH
)

find_library(Orbiter_CORE_LIBRARY
  NAMES Orbiter
  HINTS ${_orbiter_hints}
  PATH_SUFFIXES Orbitersdk/lib
  NO_DEFAULT_PATH
)

find_library(Orbiter_SDK_LIBRARY
  NAMES Orbitersdk
  HINTS ${_orbiter_hints}
  PATH_SUFFIXES Orbitersdk/lib
  NO_DEFAULT_PATH
)

if(Orbiter_INCLUDE_DIR)
  # <root>/Orbitersdk/include -> <root>
  get_filename_component(_sdk_dir ${Orbiter_INCLUDE_DIR} DIRECTORY)
  get_filename_component(Orbiter_ROOT_DIR ${_sdk_dir} DIRECTORY)
endif()

include(FindPackageHandleStandardArgs)
find_package_handle_standard_args(Orbiter
  REQUIRED_VARS Orbiter_INCLUDE_DIR Orbiter_CORE_LIBRARY Orbiter_SDK_LIBRARY Orbiter_ROOT_DIR
  FAIL_MESSAGE "Orbiter SDK not found. Pass -DORBITER_ROOT=<path to your Orbiter install>."
)

if(Orbiter_FOUND AND NOT CMAKE_SIZEOF_VOID_P EQUAL 4)
  message(FATAL_ERROR
    "Orbiter 2024 is a 32-bit application, but this build tree targets "
    "${CMAKE_SIZEOF_VOID_P}-byte pointers. Configure with '-A Win32' for a "
    "Visual Studio generator, or with an x86 toolchain for Ninja."
  )
endif()

if(Orbiter_FOUND AND NOT TARGET Orbiter::SDK)
  add_library(Orbiter::SDK INTERFACE IMPORTED)
  set_target_properties(Orbiter::SDK PROPERTIES
    INTERFACE_INCLUDE_DIRECTORIES "${Orbiter_INCLUDE_DIR}"
    INTERFACE_LINK_LIBRARIES "${Orbiter_CORE_LIBRARY};${Orbiter_SDK_LIBRARY}"
  )
endif()

mark_as_advanced(Orbiter_INCLUDE_DIR Orbiter_CORE_LIBRARY Orbiter_SDK_LIBRARY)
