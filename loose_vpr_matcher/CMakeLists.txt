cmake_minimum_required(VERSION 2.8.3)
project(loose_vpr_matcher)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall")

find_package(catkin REQUIRED COMPONENTS
  camera_model
  cv_bridge
  geometry_msgs
  loose_vpr_common
  nav_msgs
  roscpp
  sensor_msgs
  std_msgs
  vpr_loose_msgs
)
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

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES loose_vpr_matcher loose_vpr_matcher_core loose_vpr_dpl_backend loose_vpr_tensorrtbuffer
  CATKIN_DEPENDS camera_model cv_bridge geometry_msgs loose_vpr_common nav_msgs roscpp sensor_msgs std_msgs vpr_loose_msgs
)

catkin_install_python(PROGRAMS
  scripts/analyze_matcher_covariance.py
  scripts/validate_quality_evidence.py
  scripts/compare_point_models.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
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
  ${TRTBUFFER_SOURCE_DIR}/src/sample_options.cpp
  ${TRTBUFFER_SOURCE_DIR}/src/sample_utils.cpp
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
  src/matcher_diagnostics.cpp
)
target_link_libraries(loose_vpr_matcher_core
  loose_vpr_dpl_backend
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
  ${GDAL_LIBRARIES}
)
add_dependencies(loose_vpr_matcher_core ${catkin_EXPORTED_TARGETS})

add_library(loose_vpr_matcher src/loose_vpr_matcher.cpp)
target_link_libraries(loose_vpr_matcher
  loose_vpr_matcher_core
  ${catkin_LIBRARIES}
  ${OpenCV_LIBS}
)
add_dependencies(loose_vpr_matcher ${catkin_EXPORTED_TARGETS})

add_executable(loose_vpr_matcher_node src/loose_vpr_matcher_node.cpp)
target_link_libraries(loose_vpr_matcher_node loose_vpr_matcher)
add_dependencies(loose_vpr_matcher_node ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(loose_vpr_matcher_unit_tests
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
    target_link_libraries(loose_vpr_matcher_unit_tests
      ${catkin_LIBRARIES}
      ${OpenCV_LIBS}
      ${GDAL_LIBRARIES}
    )
    add_dependencies(loose_vpr_matcher_unit_tests ${catkin_EXPORTED_TARGETS})
  endif()
endif()

set_target_properties(loose_vpr_tensorrtbuffer loose_vpr_dpl_backend loose_vpr_matcher_core loose_vpr_matcher loose_vpr_matcher_node PROPERTIES
  BUILD_RPATH "${TENSORRT_LIBRARY_DIR}"
  INSTALL_RPATH "${TENSORRT_LIBRARY_DIR};$ORIGIN/..;$ORIGIN")

install(TARGETS loose_vpr_tensorrtbuffer loose_vpr_dpl_backend loose_vpr_matcher_core loose_vpr_matcher loose_vpr_matcher_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../weights/superpoint
  DESTINATION ${CATKIN_GLOBAL_SHARE_DESTINATION}/weights OPTIONAL)
install(DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/../weights/lightglue
  DESTINATION ${CATKIN_GLOBAL_SHARE_DESTINATION}/weights OPTIONAL)
