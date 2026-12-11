cmake_minimum_required(VERSION 3.16)
project(sentinel_vision LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(SENTINEL_BUILD_TESTS "Build C++ unit tests" ON)

find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(sentinel_core
  src/camera_model.cpp
  src/kalman_filter.cpp
  src/lidar_fusion.cpp
)
target_include_directories(sentinel_core PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(sentinel_core PUBLIC
  Eigen3::Eigen
)

if(SENTINEL_BUILD_TESTS)
  enable_testing()
  add_executable(test_kalman tests/test_kalman.cpp)
  target_link_libraries(test_kalman PRIVATE sentinel_core)
  add_test(NAME test_kalman COMMAND test_kalman)

  add_executable(test_camera_model tests/test_camera_model.cpp)
  target_link_libraries(test_camera_model PRIVATE sentinel_core)
  add_test(NAME test_camera_model COMMAND test_camera_model)

  add_executable(test_lidar_fusion tests/test_lidar_fusion.cpp)
  target_link_libraries(test_lidar_fusion PRIVATE sentinel_core)
  add_test(NAME test_lidar_fusion COMMAND test_lidar_fusion)

  add_executable(test_protocol tests/test_protocol.cpp)
  target_link_libraries(test_protocol PRIVATE sentinel_core)
  target_include_directories(test_protocol PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../firmware/include)
  add_test(NAME test_protocol COMMAND test_protocol)

  add_executable(test_controllers tests/test_controllers.cpp)
  target_include_directories(test_controllers PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/../firmware/include)
  add_test(NAME test_controllers COMMAND test_controllers)
endif()
