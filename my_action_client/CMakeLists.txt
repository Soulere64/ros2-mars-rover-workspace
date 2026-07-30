cmake_minimum_required(VERSION 3.8)
project(my_action_client)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(leo_description REQUIRED)
find_package(custom_interfaces REQUIRED)



add_executable(example62 src/action_client.cpp)
ament_target_dependencies(example62
  "rclcpp"
  "rclcpp_action"
  "leo_description")

add_executable(
  example65
  src/custom_action_client.cpp
)
ament_target_dependencies(
  example65
  rclcpp
  rclcpp_action
  custom_interfaces
)

install(TARGETS 
	example62
	example65
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()