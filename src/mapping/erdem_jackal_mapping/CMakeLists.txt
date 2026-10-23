cmake_minimum_required(VERSION 3.8)
project(erdem_jackal_mapping)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(fast_lio REQUIRED)          # only so that --packages-up-to builds it; no symbols are used

foreach(node xt32_to_fastlio light_products)
  add_executable(${node} src/${node}.cpp)
  ament_target_dependencies(${node} rclcpp sensor_msgs nav_msgs geometry_msgs)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(PROGRAMS scripts/extrinsics_from_tf.py scripts/quality_note.py scripts/measure_bw.py scripts/view_pcd.py scripts/view_pcd.sh scripts/setup_third_party.sh
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config rviz DESTINATION share/${PROJECT_NAME})
ament_package()
