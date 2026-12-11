cmake_minimum_required(VERSION 3.8)
project(camera_model)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem program_options system)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)

set(CAMERA_MODEL_SOURCES
  src/chessboard/Chessboard.cc
  src/calib/CameraCalibration.cc
  src/camera_models/Camera.cc
  src/camera_models/CameraFactory.cc
  src/camera_models/CostFunctionFactory.cc
  src/camera_models/PinholeCamera.cc
  src/camera_models/CataCamera.cc
  src/camera_models/EquidistantCamera.cc
  src/camera_models/ScaramuzzaCamera.cc
  src/sparse_graph/Transform.cc
  src/gpl/gpl.cc
  src/gpl/EigenQuaternionParameterization.cc
)

add_library(camera_model ${CAMERA_MODEL_SOURCES})
target_include_directories(camera_model PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${Boost_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(camera_model
  ${Boost_LIBRARIES}
  ${CERES_LIBRARIES}
  ${OpenCV_LIBS}
)

add_executable(Calibration src/intrinsic_calib.cc ${CAMERA_MODEL_SOURCES})
target_include_directories(Calibration PRIVATE
  include
  ${Boost_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(Calibration
  ${Boost_LIBRARIES}
  ${CERES_LIBRARIES}
  ${OpenCV_LIBS}
)

install(TARGETS camera_model
  EXPORT export_camera_model
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(TARGETS Calibration RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_export_targets(export_camera_model HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_libraries(camera_model)
ament_export_dependencies(Boost Ceres Eigen3 OpenCV)
ament_package(CONFIG_EXTRAS cmake/camera_model-extras.cmake)
