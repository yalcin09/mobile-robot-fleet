cmake_minimum_required(VERSION 3.8)
project(mobile_robot_localization)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc calib3d aruco)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

# Tekerlek odometrisi (bileşen + aynı adlı yürütülebilir)
add_library(wheel_odometry_component SHARED src/wheel_odometry.cpp)
target_link_libraries(wheel_odometry_component
  rclcpp::rclcpp rclcpp_components::component
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
  tf2::tf2 tf2_ros::tf2_ros)
rclcpp_components_register_node(wheel_odometry_component
  PLUGIN "WheelEncoder" EXECUTABLE wheel_odometry)

# Marker lokalizasyon çekirdeği (ROS'tan bağımsız, test ediliyor)
add_library(marker_localization_core
  src/marker_map.cpp
  src/marker_detector.cpp
  src/planar_pose_solver.cpp)
target_include_directories(marker_localization_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIRS})
target_link_libraries(marker_localization_core PUBLIC ${OpenCV_LIBS} yaml-cpp)
set_target_properties(marker_localization_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(marker_localizer_component SHARED src/marker_localizer_node.cpp)
target_link_libraries(marker_localizer_component
  marker_localization_core
  rclcpp::rclcpp rclcpp_components::component
  ${sensor_msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS}
  tf2::tf2 tf2_ros::tf2_ros cv_bridge::cv_bridge)
rclcpp_components_register_node(marker_localizer_component
  PLUGIN "mobile_robot_localization::MarkerLocalizerNode" EXECUTABLE marker_localizer)

install(TARGETS wheel_odometry_component marker_localizer_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/odom_preprocessor.py
  scripts/odometry_evaluator.py
  scripts/sim_route_driver.py
  scripts/vio_adapter.py
  scripts/stereo_sync.py
  scripts/pose_guard.py
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch maps
  DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_planar_pose_solver test/test_planar_pose_solver.cpp)
  target_link_libraries(test_planar_pose_solver marker_localization_core)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_preprocessing test/test_preprocessing.py)
  ament_add_pytest_test(test_vio_bridge test/test_vio_bridge.py)
  ament_add_pytest_test(test_relocalization test/test_relocalization.py)
  ament_add_pytest_test(test_scan_geometry test/test_scan_geometry.py)
  ament_add_pytest_test(test_map_matcher test/test_map_matcher.py)
endif()

ament_package()
