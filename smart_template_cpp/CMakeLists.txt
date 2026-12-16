cmake_minimum_required(VERSION 3.8)
project(smart_template_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# Find SmartTemplate packages
find_package(smart_template_description REQUIRED)
find_package(smart_template_interfaces REQUIRED)
find_package(smart_template_moveit_config REQUIRED)

# Create SmartTemplate node
add_executable(smart_template_node
  src/smart_template_node.cpp
)

target_include_directories(smart_template_node
  PUBLIC
    ${EIGEN3_INCLUDE_DIRS}
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

target_link_libraries(smart_template_node
  tinyxml2
)

ament_target_dependencies(smart_template_node
  rclcpp
  rclcpp_action
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  smart_template_interfaces
  smart_template_description
  smart_template_moveit_config
  Eigen3
)

# Create C++ registration broadcaster
add_executable(world_pose_listener
  src/world_pose_listener.cpp
)

ament_target_dependencies(world_pose_listener
  rclcpp
  geometry_msgs
  tf2_ros
)

# Install Python GUI module
ament_python_install_package(src)

# For Python components
if(PYTHON_INSTALL_DIR)
  # Already set
else()
  set(PYTHON_INSTALL_DIR lib/python3/dist-packages)
endif()

# Install C++ executables
install(TARGETS
  smart_template_node
  world_pose_listener
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/smart_template_gui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME smart_template_gui
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME}
)

install(FILES
  plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)

ament_package()