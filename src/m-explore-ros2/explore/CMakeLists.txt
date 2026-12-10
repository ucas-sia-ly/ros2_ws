cmake_minimum_required(VERSION 3.5)
project(explore_lite)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
set(dependencies
  rclcpp rclcpp_action geometry_msgs std_msgs sensor_msgs tf2 tf2_ros
  tf2_geometry_msgs nav2_msgs nav_msgs map_msgs nav2_costmap_2d visualization_msgs)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

add_executable(explore src/costmap_client.cpp src/explore.cpp src/frontier_search.cpp)
target_include_directories(explore PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(explore ${dependencies})
install(TARGETS explore DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/explore/ DESTINATION include/explore)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_retry_queue test/test_retry_queue.cpp)
  target_include_directories(test_retry_queue PRIVATE include)
  ament_target_dependencies(test_retry_queue geometry_msgs)
  ament_add_gtest(test_costmap_updates test/test_costmap_updates.cpp)
  target_include_directories(test_costmap_updates PRIVATE include)
  ament_target_dependencies(test_costmap_updates ${dependencies})
endif()

ament_export_include_directories(include)
ament_package()
