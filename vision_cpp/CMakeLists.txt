cmake_minimum_required(VERSION 3.16)
project(sentinel_vision LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(SENTINEL_BUILD_TESTS "Build C++ unit tests" ON)

add_library(sentinel_core
  src/kalman_filter.cpp
)
target_include_directories(sentinel_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)

if(SENTINEL_BUILD_TESTS)
  enable_testing()
  add_executable(test_kalman tests/test_kalman.cpp)
  target_link_libraries(test_kalman PRIVATE sentinel_core)
  add_test(NAME test_kalman COMMAND test_kalman)

  add_executable(test_protocol tests/test_protocol.cpp)
  target_link_libraries(test_protocol PRIVATE sentinel_core)
  target_include_directories(test_protocol PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../firmware/include)
  add_test(NAME test_protocol COMMAND test_protocol)

  add_executable(test_controllers tests/test_controllers.cpp)
  target_include_directories(test_controllers PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../firmware/include)
  add_test(NAME test_controllers COMMAND test_controllers)
endif()
