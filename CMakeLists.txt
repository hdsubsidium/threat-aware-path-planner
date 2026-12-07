cmake_minimum_required(VERSION 3.16)
project(threat_aware_path_planner LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(MSVC)
  set(TAPP_WARNINGS /W4)
else()
  set(TAPP_WARNINGS -Wall -Wextra -Wpedantic -Wshadow)
endif()

add_library(tapp_core
  src/astar.cpp
  src/grid_map.cpp
  src/path.cpp
  src/rrtstar.cpp
  src/scenario.cpp
  src/smoothing.cpp
  src/svg.cpp
  src/threat.cpp
)
target_include_directories(tapp_core PUBLIC include)
target_compile_options(tapp_core PRIVATE ${TAPP_WARNINGS})

add_executable(tapp_cli src/main.cpp)
target_link_libraries(tapp_cli PRIVATE tapp_core)
target_compile_options(tapp_cli PRIVATE ${TAPP_WARNINGS})

enable_testing()
add_executable(tapp_tests
  tests/test_geometry.cpp
  tests/test_main.cpp
  tests/test_map.cpp
  tests/test_planners.cpp
  tests/test_scenario.cpp
  tests/test_smoothing.cpp
  tests/test_svg.cpp
  tests/test_threat.cpp
)
target_link_libraries(tapp_tests PRIVATE tapp_core)
target_include_directories(tapp_tests PRIVATE tests)
target_compile_options(tapp_tests PRIVATE ${TAPP_WARNINGS})
add_test(NAME tapp_tests COMMAND tapp_tests)
