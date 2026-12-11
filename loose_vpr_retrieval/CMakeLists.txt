cmake_minimum_required(VERSION 2.8.3)
project(vpr_loose_retrieval)

find_package(catkin REQUIRED COMPONENTS
  rospy
  nav_msgs
  sensor_msgs
  vpr_loose_msgs
)

catkin_python_setup()
catkin_package()

catkin_install_python(
  PROGRAMS
    nodes/loose_vpr_retrieval_node.py
    nodes/loose_vpr_gt_retrieval_node.py
    scripts/validate_dino_trt.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES src/vpr_loose_retrieval/third_party/dino/LICENSE
  DESTINATION ${CATKIN_GLOBAL_PYTHON_DESTINATION}/vpr_loose_retrieval/third_party/dino)
# Repository-level deployment assets. TensorRT plans and generated databases
# are optional local files and should be rebuilt on the target device.
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../weights/dino
  DESTINATION ${CATKIN_GLOBAL_SHARE_DESTINATION}/weights OPTIONAL)
