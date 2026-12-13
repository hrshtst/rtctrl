cmake_minimum_required(VERSION 3.16)
project(rtctrl VERSION 0.1.0 LANGUAGES CXX)

list(APPEND CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

# build/compile_commands.json for clangd; tools/gen_compile_db.sh merges
# in the bear-captured mi-lib entries.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

option(RTCTRL_BUILD_TESTS "Build rtctrl tests" ON)

find_package(MiLib REQUIRED COMPONENTS roki roki-fd dzco liw)
find_package(Threads REQUIRED)

add_subdirectory(third_party/DynamixelSDK/c++ EXCLUDE_FROM_ALL)

include(FetchContent)
FetchContent_Declare(tomlplusplus
  GIT_REPOSITORY https://github.com/marzer/tomlplusplus.git
  GIT_TAG v3.4.0)
FetchContent_MakeAvailable(tomlplusplus)

add_library(rtctrl
  src/version.cpp
  src/milib_cpp_compat.cpp
  src/model/attitude.cpp
  src/model/chain_model.cpp
  src/model/force_budget.cpp
  src/model/joint_map.cpp
  src/model/link_force.cpp
  src/model/posture.cpp
  src/model/ptp_csv.cpp
  src/model/ptp_planner.cpp
  src/model/trajectory.cpp
  src/model/zvs_trajectory.cpp
  src/model/zvs_writer.cpp
  src/model/async_zvs_writer.cpp
  src/model/ik_solver.cpp
  src/learn/command_offset.cpp
  src/arm/link_force_interval.cpp
  src/arm/link_force_log.cpp
  src/arm/sim_arm.cpp
  src/learn/ilc_update.cpp
  src/dxl/sync_group.cpp
  src/dxl/port.cpp
  src/dxl/status_parser.cpp
  src/emu/motor_emulator.cpp
  src/emu/fake_packet_io.cpp
  src/emu/pty_bus.cpp
  src/hw/config.cpp
  src/hw/bus_profile.cpp
  src/hw/crane_x7.cpp
  src/arm/current_session.cpp
  src/learn/regressor_feedforward.cpp
  src/arm/real_arm.cpp
  src/arm/reply_paced_arm.cpp
  src/util/async_writer.cpp
  src/util/realtime.cpp)
add_library(rtctrl::rtctrl ALIAS rtctrl)
target_compile_features(rtctrl PUBLIC cxx_std_17)
target_compile_definitions(rtctrl PRIVATE RTCTRL_VERSION="${PROJECT_VERSION}")
target_include_directories(rtctrl PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
# DynamixelSDK and toml++ are implementation dependencies (no public header
# includes them). They stay PUBLIC in the build tree, where the apps and
# tests use them too, and are left out of the installed interface: there
# the package imports the installed DynamixelSDK library itself (Packaging
# below), and toml++, header-only, is compiled into the library.
target_link_libraries(rtctrl PUBLIC
  MiLib::roki
  MiLib::roki-fd
  MiLib::dzco
  MiLib::liw
  $<BUILD_INTERFACE:dynamixel_sdk>
  $<BUILD_INTERFACE:tomlplusplus::tomlplusplus>
  Threads::Threads)

# ---- Packaging: cmake --install <build> --prefix <dir> -------------------
# Installs the library, its headers, the DynamixelSDK shared library it
# links, models/ and config/ (as share/rtctrl/), and the CMake package
# (find_package(rtctrl CONFIG), target rtctrl::rtctrl). The apps, the
# examples and the tests are never installed: the apps address the real
# arm by default. A normal build only generates the package files in the
# build directory; no install rule runs.
include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
set(RTCTRL_INSTALL_CMAKEDIR ${CMAKE_INSTALL_LIBDIR}/cmake/rtctrl)
set(RTCTRL_INSTALL_DATADIR ${CMAKE_INSTALL_DATADIR}/rtctrl)

# The installed library links the installed DynamixelSDK library, which
# rtctrlConfig.cmake imports as rtctrl::dynamixel_sdk (link only: the
# public headers do not use it).
target_link_libraries(rtctrl INTERFACE
  $<INSTALL_INTERFACE:$<LINK_ONLY:rtctrl::dynamixel_sdk>>)

install(TARGETS rtctrl EXPORT rtctrlTargets
  ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
  RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
  INCLUDES DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})
# The SDK library file alone (with its soname and namelink links): the SDK
# subproject's own install rules stay out (EXCLUDE_FROM_ALL), so neither
# its headers nor its CMake package are installed.
install(TARGETS dynamixel_sdk
  LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR})
install(DIRECTORY include/rtctrl
  DESTINATION ${CMAKE_INSTALL_INCLUDEDIR}
  FILES_MATCHING PATTERN "*.hpp")
install(DIRECTORY models config
  DESTINATION ${RTCTRL_INSTALL_DATADIR})

install(EXPORT rtctrlTargets
  NAMESPACE rtctrl::
  FILE rtctrlTargets.cmake
  DESTINATION ${RTCTRL_INSTALL_CMAKEDIR})
# The SDK library's file names are known at generate time only, so the
# configured file passes through file(GENERATE) for them.
configure_package_config_file(cmake/rtctrlConfig.cmake.in
  ${CMAKE_CURRENT_BINARY_DIR}/rtctrlConfig.cmake.configured
  INSTALL_DESTINATION ${RTCTRL_INSTALL_CMAKEDIR}
  PATH_VARS CMAKE_INSTALL_LIBDIR RTCTRL_INSTALL_DATADIR)
file(GENERATE
  OUTPUT ${CMAKE_CURRENT_BINARY_DIR}/rtctrlConfig.cmake
  INPUT ${CMAKE_CURRENT_BINARY_DIR}/rtctrlConfig.cmake.configured)
# 0.x: a minor release may change the interface.
write_basic_package_version_file(
  ${CMAKE_CURRENT_BINARY_DIR}/rtctrlConfigVersion.cmake
  VERSION ${PROJECT_VERSION}
  COMPATIBILITY SameMinorVersion)
install(FILES
  ${CMAKE_CURRENT_BINARY_DIR}/rtctrlConfig.cmake
  ${CMAKE_CURRENT_BINARY_DIR}/rtctrlConfigVersion.cmake
  cmake/FindMiLib.cmake
  DESTINATION ${RTCTRL_INSTALL_CMAKEDIR})

add_subdirectory(apps)
add_subdirectory(examples)

if(RTCTRL_BUILD_TESTS)
  enable_testing()
  FetchContent_Declare(Catch2
    GIT_REPOSITORY https://github.com/catchorg/Catch2.git
    GIT_TAG v3.7.1)
  FetchContent_MakeAvailable(Catch2)
  list(APPEND CMAKE_MODULE_PATH "${catch2_SOURCE_DIR}/extras")
  add_subdirectory(tests)
endif()
