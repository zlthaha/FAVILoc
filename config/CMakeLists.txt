cmake_minimum_required(VERSION 2.8.3)
project(vins_vpr_config)

find_package(catkin REQUIRED)
catkin_package()

catkin_install_python(PROGRAMS scripts/prepare_outputs.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY ./ DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
  PATTERN "CMakeLists.txt" EXCLUDE
  PATTERN "package.xml" EXCLUDE
  PATTERN "scripts" EXCLUDE
  PATTERN "launch" EXCLUDE
  PATTERN "__pycache__" EXCLUDE)
