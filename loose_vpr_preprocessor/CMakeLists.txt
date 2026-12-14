cmake_minimum_required(VERSION 3.8)
project(loose_vpr_preprocessor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(loose_vpr_matcher REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(GDAL REQUIRED)

ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR src/${PROJECT_NAME})

include_directories(${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS} ${GDAL_INCLUDE_DIRS})
add_executable(satellite_cache_builder src/satellite_cache_builder.cpp)
ament_target_dependencies(satellite_cache_builder loose_vpr_matcher)
target_link_libraries(satellite_cache_builder
  loose_vpr_matcher::loose_vpr_matcher_core
  loose_vpr_matcher::loose_vpr_dpl_backend
  ${OpenCV_LIBS})

install(PROGRAMS nodes/preprocess_satellite.py
  scripts/build_dino_engine.py scripts/build_retrieval_database.py
  DESTINATION lib/${PROJECT_NAME})
install(TARGETS satellite_cache_builder RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
ament_package()
