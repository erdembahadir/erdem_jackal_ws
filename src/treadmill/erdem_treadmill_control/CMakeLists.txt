cmake_minimum_required(VERSION 3.8)
project(erdem_treadmill_control)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(erdem_treadmill_msgs REQUIRED)

add_library(erdem_treadmill_controllers SHARED src/controllers.cpp)
target_include_directories(erdem_treadmill_controllers PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
ament_target_dependencies(erdem_treadmill_controllers rclcpp pluginlib)
pluginlib_export_plugin_description_file(erdem_treadmill_control plugins.xml)

add_executable(controller_node src/controller_node.cpp)
ament_target_dependencies(controller_node rclcpp pluginlib geometry_msgs std_srvs erdem_treadmill_msgs)
target_include_directories(controller_node PRIVATE include)

add_executable(safety_supervisor src/safety_supervisor_node.cpp)
ament_target_dependencies(safety_supervisor rclcpp geometry_msgs std_msgs std_srvs erdem_treadmill_msgs)

install(TARGETS erdem_treadmill_controllers LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS controller_node safety_supervisor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_no_belt_inputs ../erdem_treadmill_estimator/test/test_no_belt_inputs.py)
endif()
ament_export_include_directories(include)
ament_export_libraries(erdem_treadmill_controllers)
ament_package()
