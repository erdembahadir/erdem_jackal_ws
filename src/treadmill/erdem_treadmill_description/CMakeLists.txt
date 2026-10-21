cmake_minimum_required(VERSION 3.8)
project(erdem_treadmill_description)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS scripts/generate_treadmill_sdf
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME})

# Build-time copy of the model, so `gz sim` finds model://erdem_treadmill from
# the share directory. The sim launch file regenerates it from the YAML on
# every start, so the YAML stays the single source of truth.
set(MODEL_OUT ${CMAKE_CURRENT_BINARY_DIR}/models)
add_custom_command(
  OUTPUT ${MODEL_OUT}/erdem_treadmill/model.sdf
  COMMAND ${CMAKE_COMMAND} -E env
          PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}:$ENV{PYTHONPATH}
          python3 -m erdem_treadmill_description.treadmill_model
          ${CMAKE_CURRENT_SOURCE_DIR}/config/treadmill.yaml ${MODEL_OUT}
  DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/config/treadmill.yaml
          ${CMAKE_CURRENT_SOURCE_DIR}/erdem_treadmill_description/treadmill_model.py)
add_custom_target(treadmill_model ALL DEPENDS ${MODEL_OUT}/erdem_treadmill/model.sdf)
install(DIRECTORY ${MODEL_OUT}/ DESTINATION share/${PROJECT_NAME}/models)

ament_package()
