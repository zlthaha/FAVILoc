cmake_minimum_required(VERSION 3.8)
project(vins_vpr_config)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/prepare_outputs.py
  scripts/republish_compressed_image.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ./ DESTINATION share/${PROJECT_NAME}
  PATTERN "CMakeLists.txt" EXCLUDE
  PATTERN "package.xml" EXCLUDE
  PATTERN "scripts" EXCLUDE
  PATTERN "__pycache__" EXCLUDE)

ament_package()
