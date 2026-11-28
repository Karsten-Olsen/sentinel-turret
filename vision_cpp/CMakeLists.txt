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
endif()
