cmake_minimum_required(VERSION 3.8)
project(mullet_localization_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(px4_msgs REQUIRED)

# Frame math and the guard: no ROS, so their tests need only Eigen and gtest.
add_library(localization_core STATIC src/frames.cpp src/guard.cpp)
target_compile_features(localization_core PUBLIC cxx_std_20)
target_include_directories(localization_core PUBLIC include)
target_link_libraries(localization_core PUBLIC Eigen3::Eigen)

add_executable(px4_ev_bridge src/px4_ev_bridge.cpp)
target_link_libraries(px4_ev_bridge
  localization_core rclcpp::rclcpp ${nav_msgs_TARGETS} ${px4_msgs_TARGETS})

install(TARGETS px4_ev_bridge DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frames test/test_frames.cpp)
  target_link_libraries(test_frames localization_core)
  ament_add_gtest(test_guard test/test_guard.cpp)
  target_link_libraries(test_guard localization_core)
endif()

ament_package()
