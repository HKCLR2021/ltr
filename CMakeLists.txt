cmake_minimum_required(VERSION 3.8)
project(ltr)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
               Debug Release RelWithDebInfo MinSizeRel)
endif()

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED) 
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)   # geometry_msgs::msg::TransformStamped
find_package(std_msgs REQUIRED)        # kept for backward compatibility
find_package(tf2 REQUIRED)             # tf2::Quaternion
find_package(tf2_ros REQUIRED)         # tf2_ros::StaticTransformBroadcaster

# ---- messages ----
set(msg_files
  msg/JointFeedback.msg
  msg/MotorFeedback.msg
  msg/Orientation.msg
  msg/PowerBoard.msg
  msg/PowerState.msg
  msg/RawImu.msg
  msg/SportModeCmd.msg
  msg/VelCmd.msg
  msg/HardwareState.msg
)

rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  ${srv_files}
  ${action_files}
)

# ---- wrapper library (also the component library) ----
# Register the class into the same SHARED library so the plugin factory,
# the class registration symbol, and the node implementation live together.
add_library(ltr_node SHARED
  src/ltr_robot_dog_node.cpp
  # src/ltr_factory.cpp
  src/ltr_component.cpp
)
add_library(ltr::ltr_node ALIAS ltr_node)

target_include_directories(ltr_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} "rosidl_typesupport_cpp")

target_link_libraries(ltr_node
  PUBLIC
    rclcpp::rclcpp
    rclcpp_lifecycle::rclcpp_lifecycle
    rclcpp_components::component
    sensor_msgs::sensor_msgs
    geometry_msgs::geometry_msgs
    std_msgs::std_msgs
    tf2::tf2
    tf2_ros::tf2_ros
    ${cpp_typesupport_target}
)

# Register ltr::LtrRobotDog as the component plugin.
rclcpp_components_register_nodes(ltr_node "ltr::LtrRobotDog")

install(TARGETS ltr_node
  EXPORT  export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY
  meshes
  urdf
  DESTINATION share/${PROJECT_NAME}/
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rosidl_runtime_cpp rclcpp_lifecycle)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()