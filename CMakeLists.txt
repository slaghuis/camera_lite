cmake_minimum_required(VERSION 3.5)
project(camera_lite)

# C / C++
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(image_transport REQUIRED)         # <-- add this
find_package(OpenCV 4.2.0 REQUIRED)            # non-ament
# If you really need this package, keep it; otherwise remove both here and in package.xml
find_package(camera_lite_interfaces REQUIRED)  # optional for your project

# camera_node
add_executable(camera_node src/camera_node.cpp)
ament_target_dependencies(camera_node
  rclcpp
  sensor_msgs
  cv_bridge
)
target_include_directories(camera_node PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(camera_node ${OpenCV_LIBS})

# picture_node
add_executable(picture_node src/picture_node.cpp)
ament_target_dependencies(picture_node
  rclcpp
  sensor_msgs
  cv_bridge
  image_transport
  camera_lite_interfaces
)
target_include_directories(picture_node PUBLIC ${OpenCV_INCLUDE_DIRS})
target_link_libraries(picture_node ${OpenCV_LIBS})

# Install
install(TARGETS
  camera_node
  picture_node
  DESTINATION lib/${PROJECT_NAME}
)

# Optional: install launch files if present
if(EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/launch")
  install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)
endif()

ament_package()
