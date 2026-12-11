cmake_minimum_required(VERSION 3.8)
project(loose_vpr_query)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(loose_vpr_common REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(OpenCV REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vpr_loose_msgs REQUIRED)

add_library(${PROJECT_NAME}
  src/query_image_preprocessor.cpp
  src/loose_vpr_query.cpp
)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME} ${OpenCV_LIBRARIES})
ament_target_dependencies(${PROJECT_NAME}
  builtin_interfaces cv_bridge geometry_msgs loose_vpr_common nav_msgs rclcpp
  sensor_msgs std_msgs vpr_loose_msgs
)

add_executable(loose_vpr_query_node src/loose_vpr_query_node.cpp)
target_link_libraries(loose_vpr_query_node ${PROJECT_NAME})
ament_target_dependencies(loose_vpr_query_node rclcpp)

# Runs the same image/calibration path for controlled offline comparisons.
add_executable(preprocess_query_images scripts/preprocess_query_images.cpp)
target_link_libraries(preprocess_query_images ${PROJECT_NAME} ${OpenCV_LIBRARIES})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(loose_vpr_query_unit_tests
    test/test_main.cpp
    test/query_image_preprocessor_test.cpp
    src/query_image_preprocessor.cpp
  )
  if(TARGET loose_vpr_query_unit_tests)
    target_include_directories(loose_vpr_query_unit_tests PRIVATE include ${EIGEN3_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
    target_link_libraries(loose_vpr_query_unit_tests ${OpenCV_LIBRARIES})
    ament_target_dependencies(loose_vpr_query_unit_tests geometry_msgs loose_vpr_common)
  endif()
endif()

install(TARGETS ${PROJECT_NAME} loose_vpr_query_node preprocess_query_images
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})
ament_export_dependencies(
  builtin_interfaces cv_bridge geometry_msgs loose_vpr_common nav_msgs rclcpp
  sensor_msgs std_msgs vpr_loose_msgs
)
ament_package()
