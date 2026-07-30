cmake_minimum_required(VERSION 3.8)
project(mars_rover_tasks)
 
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
 
# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(custom_interfaces REQUIRED)
find_package(std_srvs REQUIRED)



# Include directories
include_directories(include)
 
add_executable(subscriber_obstacle_detector_executable src/subscriber_obstacle_detector.cpp)
ament_target_dependencies(subscriber_obstacle_detector_executable rclcpp geometry_msgs sensor_msgs)
 
add_executable(publish_mars_rover_move_executable src/publish_mars_rover_move.cpp)
ament_target_dependencies(publish_mars_rover_move_executable rclcpp geometry_msgs)
 
# Build plant detector library
add_library(plant_detector_lib src/plant_detector.cpp)
target_link_libraries(plant_detector_lib ${OpenCV_LIBRARIES})
 
add_executable(image_plant_detector_executable src/plant_detector_node.cpp)
ament_target_dependencies(image_plant_detector_executable
  rclcpp
  sensor_msgs
  std_msgs
  nav_msgs
  cv_bridge
  OpenCV
  custom_interfaces
)
target_link_libraries(image_plant_detector_executable plant_detector_lib)
 
add_executable(autonomous_exploration_executable src/autonomous_exploration.cpp)
ament_target_dependencies(autonomous_exploration_executable
  rclcpp
  sensor_msgs
  geometry_msgs
  nav_msgs
  tf2
  tf2_geometry_msgs
)

add_executable(text_recog_node src/text_recog_node.cpp)
ament_target_dependencies(text_recog_node rclcpp sensor_msgs cv_bridge OpenCV)

add_executable(mars_rover_s_server_executable src/mars_rover_status_s_server.cpp)
ament_target_dependencies(mars_rover_s_server_executable
  rclcpp
  std_srvs
)

add_executable(text_recog_s_server_executable src/text_recog_s_server.cpp)
ament_target_dependencies(text_recog_s_server_executable
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
  std_srvs
)

add_executable(mars_rover_status_s_client_executable src/mars_rover_status_s_client.cpp)
ament_target_dependencies(mars_rover_status_s_client_executable
  rclcpp
  std_srvs
)

add_executable(text_recog_s_client_executable src/text_recog_s_client.cpp)
ament_target_dependencies(text_recog_s_client_executable
  rclcpp
  std_srvs
)

# Add the custom service server executable
add_executable(text_recog_s_server_custom_executable src/text_recog_s_server_custom.cpp)

ament_target_dependencies(text_recog_s_server_custom_executable
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
  custom_interfaces
)

# Add the custom service client executable
add_executable(text_recog_s_client_custom_executable src/text_recog_s_client_custom.cpp)

ament_target_dependencies(text_recog_s_client_custom_executable
  rclcpp
  custom_interfaces
)



install(TARGETS
  subscriber_obstacle_detector_executable
  publish_mars_rover_move_executable
  image_plant_detector_executable
  autonomous_exploration_executable
  text_recog_node
  mars_rover_s_server_executable
  text_recog_s_server_executable
  mars_rover_status_s_client_executable
  text_recog_s_client_executable
  text_recog_s_server_custom_executable
  text_recog_s_client_custom_executable
  DESTINATION lib/${PROJECT_NAME})
 
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME}/)
 
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()
 
ament_package()