cmake_minimum_required(VERSION 2.8.3)
project(loose_vpr_common)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(catkin REQUIRED COMPONENTS geometry_msgs roscpp)
find_package(Eigen3 REQUIRED)

# catkin_package checks the dependency name's conventional mixed-case export.
set(Eigen3_INCLUDE_DIRS ${EIGEN3_INCLUDE_DIRS})

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS geometry_msgs roscpp
  DEPENDS Eigen3
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(loose_vpr_common_unit_tests test/common_math_test.cpp)
  if(TARGET loose_vpr_common_unit_tests)
    target_link_libraries(loose_vpr_common_unit_tests ${catkin_LIBRARIES})
  endif()
endif()

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
