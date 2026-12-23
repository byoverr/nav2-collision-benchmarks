cmake_minimum_required(VERSION 3.16)
project(nav2_collision_benchmarks LANGUAGES CXX)
find_package(nav2_mppi_controller REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
file(GLOB plugins CONFIGURE_DEPENDS checkers/*.cpp)
set(factory_declarations "")
set(factory_calls "")
foreach(file IN LISTS plugins)
  get_filename_component(id "${file}" NAME_WE)
  if(NOT id MATCHES "^[a-z][a-z0-9_]*$")
    message(FATAL_ERROR "Use a lowercase C++ identifier for ${file}")
  endif()
  string(APPEND factory_declarations "std::unique_ptr<Checker> make_${id}();\n")
  string(APPEND factory_calls "  result.push_back(make_${id}());\n")
endforeach()
configure_file(src/registry.inc.in registry.inc @ONLY)

execute_process(COMMAND "${Python3_EXECUTABLE}" tools/adapter.py "${NAV2_SRC}" "${CMAKE_CURRENT_BINARY_DIR}"
  WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}" RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "Cannot generate adapter from NAV2_SRC")
endif()
add_executable(collision_bench
  src/main.cpp
  src/methods.cpp
  src/scenes.cpp
  src/direct.cpp
  src/critic.cpp
  "${CMAKE_CURRENT_BINARY_DIR}/adapted.cpp" ${plugins})
target_include_directories(collision_bench PRIVATE "${CMAKE_CURRENT_BINARY_DIR}")
target_link_libraries(collision_bench PRIVATE nav2_mppi_controller::mppi_critics nav2_mppi_controller::mppi_controller)
add_executable(edge_test tests/edges.cpp)
foreach(target collision_bench edge_test)
  target_compile_features(${target} PRIVATE cxx_std_20)
  target_include_directories(${target} PRIVATE include checkers)
  target_link_libraries(${target} PRIVATE nav2_costmap_2d::nav2_costmap_2d_core)
endforeach()
enable_testing()
add_test(NAME edges COMMAND edge_test)
