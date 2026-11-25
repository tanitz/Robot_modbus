cmake_minimum_required(VERSION 3.16)
project(robot_mitsu_core VERSION 0.1.0 LANGUAGES CXX)

# ---------------------------------------------------------------------------
# robot_mitsu_core - build layout (see docs/BUILD.md and docs/ARCHITECTURE.md)
#
#   Per module <m> (plc store motion seq server app) there are THREE targets,
#   all globbed with CONFIGURE_DEPENDS (a new .cpp is picked up at the next
#   build, nobody edits this file):
#
#     rmc_<m>        OBJECT library  src/<m>/*.cpp        the REAL code of the
#                                    implementer (may be empty at first)
#     rmc_<m>_stub   STATIC library  src/<m>/stub/*.cpp   the FROZEN skeleton
#                                    stubs, one file per public header
#     rmc_<m>_deps   INTERFACE       include dirs + external libraries
#
#   An executable gets ALL real objects of the modules it uses, then the stub
#   archives: the linker takes a stub file only for functions nobody has
#   implemented yet. A header that is implemented only in part gives a
#   "multiple definition" error on purpose (docs/BUILD.md section 2).
#
#       rmc_common (INTERFACE, header-only)      include/robot_mitsu_core/common
#       plc      <- common                                  (no ROS)
#       store    <- common, nlohmann                        (no ROS)
#       motion   <- plc, store, rclcpp, moveit_msgs, tf2_ros, Eigen3
#       seq      <- motion (and with it plc + store)
#       server   <- nlohmann, Boost (Beast/Asio headers), OpenSSL
#                   (NO other module: it only knows its own headers)
#       app      <- seq, server, rclcpp, ament_index_cpp
#
#   Nothing lower may include a header of something higher.
#
#   A source file named main.cpp or *_main.cpp is NOT part of a module
#   library; it belongs to an executable:
#       robot_mitsu_core    src/app/main.cpp
#       robot_mitsu_passwd  src/server/passwd_main.cpp
#
#   one gtest executable per module from test/<module>/*.cpp (+ the shared,
#   header-only test helpers in test/support/):
#       rmc_test_common rmc_test_plc rmc_test_store rmc_test_motion
#       rmc_test_seq rmc_test_server rmc_test_app
#   and one aggregate target per implementer (for colcon --cmake-target):
#       rmc_dev_plc rmc_dev_store rmc_dev_motion rmc_dev_seq rmc_dev_server_app
#
#   RMC_LOWER_REAL (default ON): what a TEST target links for the modules
#   BELOW its own.  ON  = their real objects + stubs (the truth; what the
#   integrator and CI build).  OFF = only their frozen stubs: the lower
#   modules' sources are not even compiled, so a half-written file of another
#   implementer cannot break your test build
#   (colcon ... --cmake-args -DRMC_LOWER_REAL=OFF).
# ---------------------------------------------------------------------------

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost 1.74 REQUIRED)            # headers only (Beast / Asio)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)

set(RMC_INCLUDE_DIR ${CMAKE_CURRENT_SOURCE_DIR}/include)
set(RMC_THIRD_PARTY_DIR ${CMAKE_CURRENT_SOURCE_DIR}/third_party)

option(RMC_LOWER_REAL
  "Test targets link the REAL sources of the modules below their own (OFF: only their frozen stubs)" ON)

# ---- helpers ---------------------------------------------------------------
# rmc_module_sources(<out var> <module>): src/<module>/*.cpp without mains
# (stubs live one directory down and are not matched).
function(rmc_module_sources out module)
  file(GLOB _srcs CONFIGURE_DEPENDS
       ${CMAKE_CURRENT_SOURCE_DIR}/src/${module}/*.cpp)
  list(FILTER _srcs EXCLUDE REGEX "(^|/|_)main\\.cpp$")
  set(${out} ${_srcs} PARENT_SCOPE)
endfunction()

# rmc_placeholder(<out var> <name> <content>): a generated translation unit
# for a directory that has no source yet (written once, so it never causes a
# rebuild). A module / test directory without sources still configures.
function(rmc_placeholder out name content)
  set(_file ${CMAKE_CURRENT_BINARY_DIR}/rmc_placeholder_${name}.cpp)
  if(NOT EXISTS ${_file})
    file(WRITE ${_file} "${content}")
  endif()
  set(${out} ${_file} PARENT_SCOPE)
endfunction()

# rmc_add_module(<module>): rmc_<module> (OBJECT, real), rmc_<module>_stub
# (STATIC, frozen stubs), rmc_<module>_deps (INTERFACE, usage requirements).
function(rmc_add_module module)
  add_library(rmc_${module}_deps INTERFACE)
  target_include_directories(rmc_${module}_deps INTERFACE
    $<BUILD_INTERFACE:${RMC_INCLUDE_DIR}>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
  # the vendored nlohmann/json is a system include: no warnings from it
  target_include_directories(rmc_${module}_deps SYSTEM INTERFACE
    $<BUILD_INTERFACE:${RMC_THIRD_PARTY_DIR}>
    $<INSTALL_INTERFACE:include/${PROJECT_NAME}/third_party>)
  target_compile_features(rmc_${module}_deps INTERFACE cxx_std_17)

  rmc_module_sources(_srcs ${module})
  if(NOT _srcs)
    rmc_placeholder(_srcs module_${module}
      "// generated: src/${module}/ has no real source yet\nnamespace rmc { extern const int kNoSourcesYet_${module}; const int kNoSourcesYet_${module} = 0; }\n")
  endif()
  add_library(rmc_${module} OBJECT ${_srcs})
  target_link_libraries(rmc_${module} PUBLIC rmc_${module}_deps)

  file(GLOB _stubs CONFIGURE_DEPENDS
       ${CMAKE_CURRENT_SOURCE_DIR}/src/${module}/stub/*.cpp)
  if(NOT _stubs)
    rmc_placeholder(_stubs stub_${module}
      "// generated: src/${module}/stub/ is empty\nnamespace rmc { extern const int kNoStubs_${module}; const int kNoStubs_${module} = 0; }\n")
  endif()
  add_library(rmc_${module}_stub STATIC ${_stubs})
  target_link_libraries(rmc_${module}_stub PUBLIC rmc_${module}_deps)
endfunction()

# rmc_link_modules(<target> <real?> <module>...): link the modules, highest
# first. For every module the stub archive is linked; its real objects are
# linked when <real?> is TRUE - the FIRST module (the target's own) always
# gets its real objects. Plain target_link_libraries signature on purpose:
# ament_add_gtest uses it too and the two signatures cannot be mixed.
function(rmc_link_modules target real)
  set(_own TRUE)
  set(_objects)
  set(_stubs)
  set(_deps)
  foreach(module ${ARGN})
    if(_own OR real)
      list(APPEND _objects rmc_${module})
    endif()
    list(APPEND _stubs rmc_${module}_stub)
    list(APPEND _deps rmc_${module}_deps)
    set(_own FALSE)
  endforeach()
  target_link_libraries(${target} ${_objects} ${_stubs} ${_deps})
endfunction()

# ---- header-only common ------------------------------------------------------
add_library(rmc_common INTERFACE)
target_include_directories(rmc_common INTERFACE
  $<BUILD_INTERFACE:${RMC_INCLUDE_DIR}>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_compile_features(rmc_common INTERFACE cxx_std_17)

# ---- plc: no ROS, no Boost, no JSON -----------------------------------------
rmc_add_module(plc)
target_link_libraries(rmc_plc_deps INTERFACE rmc_common Threads::Threads)

# ---- store: no ROS -------------------------------------------------------------
rmc_add_module(store)
target_link_libraries(rmc_store_deps INTERFACE rmc_common Threads::Threads)

# ---- motion ---------------------------------------------------------------------
rmc_add_module(motion)
target_link_libraries(rmc_motion_deps INTERFACE rmc_plc_deps rmc_store_deps Eigen3::Eigen)
ament_target_dependencies(rmc_motion_deps INTERFACE
  rclcpp sensor_msgs geometry_msgs moveit_msgs tf2 tf2_ros)

# ---- seq --------------------------------------------------------------------------
rmc_add_module(seq)
target_link_libraries(rmc_seq_deps INTERFACE rmc_motion_deps)

# ---- server: Boost.Beast + OpenSSL + nlohmann, nothing else --------------------
rmc_add_module(server)
target_include_directories(rmc_server_deps SYSTEM INTERFACE ${Boost_INCLUDE_DIRS})
target_link_libraries(rmc_server_deps INTERFACE OpenSSL::SSL OpenSSL::Crypto Threads::Threads)

# ---- app ----------------------------------------------------------------------------
rmc_add_module(app)
target_link_libraries(rmc_app_deps INTERFACE rmc_seq_deps rmc_server_deps)
ament_target_dependencies(rmc_app_deps INTERFACE rclcpp ament_index_cpp)
target_compile_definitions(rmc_app_deps INTERFACE RMC_VERSION="${PROJECT_VERSION}")

# ---- executables (always the real objects of every module + the stubs) ---------------
add_executable(robot_mitsu_core src/app/main.cpp)
rmc_link_modules(robot_mitsu_core TRUE app seq motion store plc server)

add_executable(robot_mitsu_passwd src/server/passwd_main.cpp)
rmc_link_modules(robot_mitsu_passwd TRUE server)

# ---- install ----------------------------------------------------------------------------
install(TARGETS robot_mitsu_core robot_mitsu_passwd
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/robot_mitsu_ui scripts/robot_mitsu_webdev
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY web launch config
  DESTINATION share/${PROJECT_NAME})
install(DIRECTORY scripts
  DESTINATION share/${PROJECT_NAME} USE_SOURCE_PERMISSIONS)
install(DIRECTORY docs
  DESTINATION share/${PROJECT_NAME})

# ---- tests --------------------------------------------------------------------------------
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  # rmc_add_test(<module> [lower modules, highest first]): gtest executable
  # rmc_test_<module> from test/<module>/*.cpp. RMC_TEST_DATA_DIR /
  # RMC_SOURCE_DIR / RMC_WORKSPACE_DIR are compile definitions so tests can
  # find fixtures without a cwd contract. test/support/ (shared header-only
  # fakes) is on the include path of every test.
  function(rmc_add_test module)
    file(GLOB _tsrcs CONFIGURE_DEPENDS
         ${CMAKE_CURRENT_SOURCE_DIR}/test/${module}/*.cpp)
    if(NOT _tsrcs)
      rmc_placeholder(_tsrcs test_${module}
        "// generated: test/${module}/ has no test yet\nnamespace rmc { extern const int kNoTestsYet_${module}; const int kNoTestsYet_${module} = 0; }\n")
    endif()
    ament_add_gtest(rmc_test_${module} ${_tsrcs} TIMEOUT 300)
    if(TARGET rmc_test_${module})
      if(module STREQUAL "common")
        target_link_libraries(rmc_test_${module} rmc_common)
      else()
        rmc_link_modules(rmc_test_${module} ${RMC_LOWER_REAL} ${module} ${ARGN})
      endif()
      target_include_directories(rmc_test_${module} PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/test/${module}
        ${CMAKE_CURRENT_SOURCE_DIR}/test/support)
      target_include_directories(rmc_test_${module} SYSTEM PRIVATE
        ${RMC_THIRD_PARTY_DIR})
      get_filename_component(_ws "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
      target_compile_definitions(rmc_test_${module} PRIVATE
        RMC_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/${module}/data"
        RMC_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
        RMC_WORKSPACE_DIR="${_ws}")
    endif()
  endfunction()

  rmc_add_test(common)
  rmc_add_test(plc)
  rmc_add_test(store)
  rmc_add_test(motion plc store)
  rmc_add_test(seq motion plc store)
  rmc_add_test(server)
  rmc_add_test(app seq motion store plc server)

  # One build target per implementer (colcon's --cmake-target takes exactly
  # ONE target): rmc_dev_<who> builds everything that implementer tests.
  foreach(_who common plc store motion seq)
    if(TARGET rmc_test_${_who})
      add_custom_target(rmc_dev_${_who} DEPENDS rmc_test_${_who})
    endif()
  endforeach()
  if(TARGET rmc_test_server AND TARGET rmc_test_app)
    add_custom_target(rmc_dev_server_app DEPENDS rmc_test_server rmc_test_app robot_mitsu_passwd)
  endif()
endif()

ament_package()
