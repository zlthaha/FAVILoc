cmake_minimum_required(VERSION 2.8.3)
project(loose_vpr_preprocessor)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS loose_vpr_matcher rospy vpr_loose_retrieval)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(GDAL REQUIRED)

catkin_python_setup()
catkin_package(CATKIN_DEPENDS loose_vpr_matcher rospy vpr_loose_retrieval)

include_directories(${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS} ${GDAL_INCLUDE_DIRS})
add_executable(satellite_cache_builder src/satellite_cache_builder.cpp)
target_link_libraries(satellite_cache_builder ${catkin_LIBRARIES} ${OpenCV_LIBS})
add_dependencies(satellite_cache_builder ${catkin_EXPORTED_TARGETS})

catkin_install_python(PROGRAMS nodes/preprocess_satellite.py
  scripts/build_dino_engine.py scripts/build_retrieval_database.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(TARGETS satellite_cache_builder RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
