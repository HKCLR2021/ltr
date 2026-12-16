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
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)   # NEW - geometry_msgs::msg::Twist
find_package(std_msgs REQUIRED)        # NEW - std_msgs::msg::UInt8

# ---- messages ----
set(msg_files
  msg/PowerState.msg
  msg/SportModeCmd.msg
  msg/VelCmd.msg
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
  src/ltr_node.cpp
  src/ltr_factory.cpp
  src/ltr_component.cpp   # NEW - holds RCLCPP_COMPONENTS_REGISTER_NODE(ltr::LtrNode)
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
    rclcpp_components::component
    sensor_msgs::sensor_msgs
    geometry_msgs::geometry_msgs
    std_msgs::std_msgs
    ${cpp_typesupport_target}
)

# NEW: emit the ament_index resource + plugin description XML for ltr::LtrNode
rclcpp_components_register_nodes(ltr_node "ltr::LtrNode")

install(TARGETS ltr_node
  EXPORT  export_${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
  RUNTIME DESTINATION bin
)
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(rclcpp rosidl_runtime_cpp)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()