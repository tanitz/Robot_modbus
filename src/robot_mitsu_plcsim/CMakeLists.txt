cmake_minimum_required(VERSION 3.16)
project(robot_mitsu_plcsim VERSION 0.1.0 LANGUAGES CXX)

# ---------------------------------------------------------------------------
# robot_mitsu_plcsim - simulator of plc_v3_4.st behind a Modbus TCP server.
#
# INDEPENDENT of robot_mitsu_core (ARCHITECTURE 2.5): it must not include,
# link or copy anything from that package - it is a second, separate reading
# of the ladder. Dependencies: the C++17 standard library, POSIX sockets,
# pthreads. No ROS libraries, no Boost, no JSON library.
#
#   src/*.cpp            -> static library plcsim_lib (everything but main.cpp)
#   src/main.cpp         -> executable robot_mitsu_plcsim
#   test/*.cpp           -> gtest executable plcsim_test (links plcsim_lib)
# Sources are globbed (CONFIGURE_DEPENDS): nobody edits this file.
# ---------------------------------------------------------------------------

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Threads REQUIRED)

file(GLOB PLCSIM_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp)
list(FILTER PLCSIM_SOURCES EXCLUDE REGEX "(^|/)main\\.cpp$")

add_library(plcsim_lib STATIC ${PLCSIM_SOURCES})
target_include_directories(plcsim_lib PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(plcsim_lib PUBLIC Threads::Threads)
target_compile_features(plcsim_lib PUBLIC cxx_std_17)
target_compile_definitions(plcsim_lib PUBLIC PLCSIM_VERSION="${PROJECT_VERSION}")

add_executable(robot_mitsu_plcsim src/main.cpp)
target_link_libraries(robot_mitsu_plcsim PRIVATE plcsim_lib)

install(TARGETS robot_mitsu_plcsim RUNTIME DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  file(GLOB PLCSIM_TESTS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/test/*.cpp)
  ament_add_gtest(plcsim_test ${PLCSIM_TESTS} TIMEOUT 300)
  if(TARGET plcsim_test)
    target_link_libraries(plcsim_test plcsim_lib)
    get_filename_component(_ws "${CMAKE_CURRENT_SOURCE_DIR}/../.." ABSOLUTE)
    target_compile_definitions(plcsim_test PRIVATE
      PLCSIM_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
      PLCSIM_WORKSPACE_DIR="${_ws}"
      PLCSIM_EXECUTABLE="$<TARGET_FILE:robot_mitsu_plcsim>")
    add_dependencies(plcsim_test robot_mitsu_plcsim)
  endif()
endif()

ament_package()
