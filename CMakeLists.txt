cmake_minimum_required(VERSION 3.8)
project(ur_pick_and_place_moveit)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(rclcpp REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(yolo_msgs REQUIRED)
find_package(ur_rtde REQUIRED)

add_executable(ur_pick_and_place_moveit src/ur_pick_and_place_moveit.cpp)
target_include_directories(ur_pick_and_place_moveit PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(ur_pick_and_place_moveit PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  ur_pick_and_place_moveit
  "moveit_ros_planning_interface"
  "rclcpp"
  "yolo_msgs"
)
target_link_libraries(ur_pick_and_place_moveit ur_rtde::rtde)

install(TARGETS ur_pick_and_place_moveit
  DESTINATION lib/${PROJECT_NAME})

add_executable(ur_handover src/ur_handover.cpp)
target_include_directories(ur_handover PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_compile_features(ur_handover PUBLIC c_std_99 cxx_std_17)  # Require C99 and C++17
ament_target_dependencies(
  ur_handover
  "geometry_msgs"
  "moveit_ros_planning_interface"
  "rclcpp"
  "shape_msgs"
  "tf2"
  "tf2_geometry_msgs"
  "visualization_msgs"
  "yolo_msgs"
)
target_link_libraries(ur_handover ur_rtde::rtde)

install(TARGETS ur_handover
  DESTINATION lib/${PROJECT_NAME})

# Install launch files.
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
