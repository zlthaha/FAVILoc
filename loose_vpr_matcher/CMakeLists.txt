cmake_minimum_required(VERSION 3.8)
project(loose_vpr_matcher)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_gtest REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(loose_vpr_common REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(vpr_loose_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(GDAL REQUIRED)
find_package(CUDA REQUIRED)

set(DPL_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/dpl")
set(TRTBUFFER_SOURCE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/third_party/tensorrtbuffer")
set(TENSORRT_ROOT "$ENV{TENSORRT_ROOT}" CACHE PATH "TensorRT install root")
set(TENSORRT_LIBRARY_DIR "$ENV{TENSORRT_LIBRARY_DIR}" CACHE PATH "TensorRT libraries")
find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  HINTS "${TENSORRT_ROOT}/include"
        "${TENSORRT_ROOT}/targets/${CMAKE_LIBRARY_ARCHITECTURE}/include")
find_library(NVINFER_LIBRARY nvinfer
  HINTS "${TENSORRT_LIBRARY_DIR}" "${TENSORRT_ROOT}/lib" "${TENSORRT_ROOT}/lib64"
        "${TENSORRT_ROOT}/targets/${CMAKE_LIBRARY_ARCHITECTURE}/lib")
find_library(NVONNXPARSER_LIBRARY nvonnxparser
  HINTS "${TENSORRT_LIBRARY_DIR}" "${TENSORRT_ROOT}/lib" "${TENSORRT_ROOT}/lib64"
        "${TENSORRT_ROOT}/targets/${CMAKE_LIBRARY_ARCHITECTURE}/lib")
if(NOT TENSORRT_INCLUDE_DIR OR NOT NVINFER_LIBRARY OR NOT NVONNXPARSER_LIBRARY)
  message(FATAL_ERROR "TensorRT headers/libraries not found. Set TENSORRT_ROOT or TENSORRT_INCLUDE_DIR and TENSORRT_LIBRARY_DIR.")
endif()
if(NOT TENSORRT_LIBRARY_DIR)
  get_filename_component(TENSORRT_LIBRARY_DIR "${NVINFER_LIBRARY}" DIRECTORY)
endif()

include_directories(
  include
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${GDAL_INCLUDE_DIRS}
  ${CUDA_INCLUDE_DIRS}
  ${TENSORRT_INCLUDE_DIR}
  ${DPL_SOURCE_DIR}
  ${TRTBUFFER_SOURCE_DIR}/include
)

add_library(loose_vpr_tensorrtbuffer
  ${TRTBUFFER_SOURCE_DIR}/src/logger.cpp
)
target_link_libraries(loose_vpr_tensorrtbuffer ${CUDA_CUDART_LIBRARY} ${NVINFER_LIBRARY})

add_library(loose_vpr_dpl_backend
  src/dpl_backend.cpp
  ${DPL_SOURCE_DIR}/super_point.cpp
  ${DPL_SOURCE_DIR}/light_glue.cpp
)
target_link_libraries(loose_vpr_dpl_backend
  ${OpenCV_LIBS}
  ${CUDA_LIBRARIES}
  ${CUDA_CUDART_LIBRARY}
  ${NVINFER_LIBRARY}
  ${NVONNXPARSER_LIBRARY}
  loose_vpr_tensorrtbuffer
)

add_library(loose_vpr_matcher_core
  src/candidate_cluster_covariance.cpp
  src/match_geometry.cpp
  src/query_image_rotation.cpp
  src/satellite_feature_cache.cpp
  src/satellite_georeference.cpp
  src/yaw_initializer.cpp
  src/loose_vpr_matcher_core.cpp
)
ament_target_dependencies(loose_vpr_matcher_core
  builtin_interfaces cv_bridge geometry_msgs loose_vpr_common nav_msgs rclcpp vpr_loose_msgs)
target_link_libraries(loose_vpr_matcher_core
  loose_vpr_dpl_backend
  ${OpenCV_LIBS}
  ${GDAL_LIBRARIES}
)

add_library(loose_vpr_matcher src/loose_vpr_matcher.cpp)
ament_target_dependencies(loose_vpr_matcher
  cv_bridge nav_msgs rclcpp sensor_msgs std_msgs vpr_loose_msgs)
target_link_libraries(loose_vpr_matcher loose_vpr_matcher_core ${OpenCV_LIBS})

add_executable(loose_vpr_matcher_node src/loose_vpr_matcher_node.cpp)
ament_target_dependencies(loose_vpr_matcher_node rclcpp)
target_link_libraries(loose_vpr_matcher_node loose_vpr_matcher)

ament_add_gtest(loose_vpr_matcher_unit_tests
  test/test_main.cpp
  test/query_image_rotation_test.cpp
  test/satellite_feature_cache_test.cpp
  test/yaw_initializer_test.cpp
  test/match_geometry_test.cpp
  test/candidate_cluster_covariance_test.cpp
  src/candidate_cluster_covariance.cpp
  src/query_image_rotation.cpp
  src/satellite_feature_cache.cpp
  src/yaw_initializer.cpp
  src/match_geometry.cpp
  src/satellite_georeference.cpp
)
if(TARGET loose_vpr_matcher_unit_tests)
  ament_target_dependencies(loose_vpr_matcher_unit_tests
    builtin_interfaces cv_bridge geometry_msgs loose_vpr_common nav_msgs rclcpp sensor_msgs std_msgs vpr_loose_msgs)
  target_link_libraries(loose_vpr_matcher_unit_tests ${OpenCV_LIBS} ${GDAL_LIBRARIES})
endif()

set_target_properties(loose_vpr_tensorrtbuffer loose_vpr_dpl_backend loose_vpr_matcher_core loose_vpr_matcher loose_vpr_matcher_node PROPERTIES
  BUILD_RPATH "${TENSORRT_LIBRARY_DIR}"
  INSTALL_RPATH "${TENSORRT_LIBRARY_DIR};$ORIGIN/..;$ORIGIN")

foreach(matcher_library loose_vpr_tensorrtbuffer loose_vpr_dpl_backend loose_vpr_matcher_core loose_vpr_matcher)
  target_include_directories(${matcher_library} PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>)
endforeach()

install(TARGETS loose_vpr_tensorrtbuffer loose_vpr_dpl_backend loose_vpr_matcher_core loose_vpr_matcher
  EXPORT loose_vpr_matcher_targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(TARGETS loose_vpr_matcher_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/analyze_matcher_covariance.py
  scripts/validate_quality_evidence.py
  scripts/compare_point_models.py
  scripts/diagnose_raw_td02_homography.py
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../weights/superpoint
  DESTINATION share/${PROJECT_NAME}/weights OPTIONAL)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../weights/lightglue
  DESTINATION share/${PROJECT_NAME}/weights OPTIONAL)

ament_export_include_directories(include)
ament_export_targets(loose_vpr_matcher_targets HAS_LIBRARY_TARGET)
ament_export_libraries(loose_vpr_matcher loose_vpr_matcher_core loose_vpr_dpl_backend loose_vpr_tensorrtbuffer)
ament_export_dependencies(builtin_interfaces cv_bridge geometry_msgs loose_vpr_common nav_msgs rclcpp sensor_msgs std_msgs vpr_loose_msgs)
ament_package()
