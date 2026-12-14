cmake_minimum_required(VERSION 3.8)
project(vpr_loose_retrieval)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vpr_loose_msgs REQUIRED)

ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR src/${PROJECT_NAME})

install(PROGRAMS
  nodes/loose_vpr_retrieval_node.py
  nodes/loose_vpr_gt_retrieval_node.py
  scripts/validate_dino_trt.py
  scripts/benchmark_dino_trt.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)
install(FILES src/${PROJECT_NAME}/third_party/dino/LICENSE
  DESTINATION ${PYTHON_INSTALL_DIR}/${PROJECT_NAME}/third_party/dino
)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../weights/dino
  DESTINATION share/weights OPTIONAL
)

ament_export_dependencies(nav_msgs sensor_msgs vpr_loose_msgs)
ament_package()
