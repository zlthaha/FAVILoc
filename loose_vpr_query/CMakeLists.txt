cmake_minimum_required(VERSION 2.8.3)
project(loose_vpr_query)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS
  cv_bridge
  loose_vpr_common
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  vpr_loose_msgs
)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES loose_vpr_query
  CATKIN_DEPENDS cv_bridge loose_vpr_common nav_msgs roscpp sensor_msgs std_msgs vpr_loose_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)

add_library(loose_vpr_query
  src/query_image_preprocessor.cpp
  src/loose_vpr_query.cpp
)
target_link_libraries(loose_vpr_query ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
add_dependencies(loose_vpr_query ${catkin_EXPORTED_TARGETS})

add_executable(loose_vpr_query_node src/loose_vpr_query_node.cpp)
target_link_libraries(loose_vpr_query_node loose_vpr_query)
add_dependencies(loose_vpr_query_node ${catkin_EXPORTED_TARGETS})

# Runs the same image/calibration path for controlled offline comparisons.
add_executable(preprocess_query_images scripts/preprocess_query_images.cpp)
target_link_libraries(preprocess_query_images loose_vpr_query ${OpenCV_LIBRARIES})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(loose_vpr_query_unit_tests
    test/test_main.cpp
    test/query_image_preprocessor_test.cpp
    src/query_image_preprocessor.cpp
  )
  if(TARGET loose_vpr_query_unit_tests)
    target_link_libraries(loose_vpr_query_unit_tests ${catkin_LIBRARIES} ${OpenCV_LIBRARIES})
    add_dependencies(loose_vpr_query_unit_tests ${catkin_EXPORTED_TARGETS})
  endif()
endif()

install(TARGETS loose_vpr_query loose_vpr_query_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
