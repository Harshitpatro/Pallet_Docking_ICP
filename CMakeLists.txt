cmake_minimum_required(VERSION 3.8)
project(pallet_docking)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --- Dependencies ---
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(angles REQUIRED)

# --- Action definitions ---
rosidl_generate_interfaces(${PROJECT_NAME}
  "action/Dock.action"
  "action/Undock.action"
  DEPENDENCIES geometry_msgs
)

# --- Dock detection node ---
add_executable(dock_detect_node src/detect_icp_node.cpp)
ament_target_dependencies(dock_detect_node
  rclcpp sensor_msgs geometry_msgs tf2 tf2_ros tf2_geometry_msgs visualization_msgs
)
target_compile_features(dock_detect_node PUBLIC cxx_std_17)
install(TARGETS dock_detect_node
  DESTINATION lib/${PROJECT_NAME}
)

# --- MPC planner node ---
add_executable(dock_mpc_planner_node src/dock_mpc_planner_node.cpp)
ament_target_dependencies(dock_mpc_planner_node
  rclcpp geometry_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs
)
target_compile_features(dock_mpc_planner_node PUBLIC cxx_std_17)
install(TARGETS dock_mpc_planner_node
  DESTINATION lib/${PROJECT_NAME}
)

# --- Docking action server node ---
add_executable(pallet_dock_action_server src/pallet_dock_action_server.cpp)
ament_target_dependencies(pallet_dock_action_server
  rclcpp
  rclcpp_action
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  angles
)
target_compile_features(pallet_dock_action_server PUBLIC cxx_std_17)

# Link to generated action interface
rosidl_target_interfaces(pallet_dock_action_server
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

install(TARGETS pallet_dock_action_server
  DESTINATION lib/${PROJECT_NAME}
)

# --- Install launch files ---
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

# --- Install config files ---
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# --- Install scripts ---
install(
  DIRECTORY scripts/
  DESTINATION lib/${PROJECT_NAME}
  FILE_PERMISSIONS OWNER_EXECUTE OWNER_WRITE OWNER_READ
                   GROUP_EXECUTE GROUP_READ
                   WORLD_EXECUTE WORLD_READ
)

ament_package()


