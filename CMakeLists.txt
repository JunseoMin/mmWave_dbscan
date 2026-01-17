cmake_minimum_required(VERSION 3.8)
project(mmwave_dbscan)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(pcl_ros REQUIRED)

# PCL 찾기 (필수)
find_package(PCL REQUIRED)

add_executable(mmwave_dbscan_node src/mmwave_dbscan_node.cpp)

target_include_directories(mmwave_dbscan_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${PCL_INCLUDE_DIRS} # PCL 헤더 경로
)

target_link_libraries(mmwave_dbscan_node
  ${PCL_LIBRARIES} # PCL 라이브러리 링크
)

ament_target_dependencies(mmwave_dbscan_node
  rclcpp
  sensor_msgs
  visualization_msgs
  pcl_conversions
  pcl_ros
)

install(TARGETS mmwave_dbscan_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()