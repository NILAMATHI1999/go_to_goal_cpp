cmake_minimum_required(VERSION 3.8)
project(go_to_goal_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)
find_package(std_msgs REQUIRED)
find_package(action_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/GoToGoal.action"
)

add_executable(go_to_goal_server src/go_to_goal_server.cpp)
ament_target_dependencies(go_to_goal_server rclcpp rclcpp_action)
rosidl_target_interfaces(go_to_goal_server ${PROJECT_NAME} "rosidl_typesupport_cpp")

add_executable(go_to_goal_client src/go_to_goal_client.cpp)
ament_target_dependencies(go_to_goal_client rclcpp rclcpp_action)
rosidl_target_interfaces(go_to_goal_client ${PROJECT_NAME} "rosidl_typesupport_cpp")

install(TARGETS
  go_to_goal_server
  go_to_goal_client
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
