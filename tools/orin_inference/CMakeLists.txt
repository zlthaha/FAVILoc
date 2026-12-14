cmake_minimum_required(VERSION 3.18)
project(orin_vpr_inference_smoke LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)

find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Eigen3 REQUIRED)
find_package(CUDAToolkit REQUIRED)

set(MATCHER_DIR "${CMAKE_CURRENT_LIST_DIR}/../../loose_vpr_matcher")
set(DPL_DIR "${MATCHER_DIR}/third_party/dpl")
set(TRTBUFFER_DIR "${MATCHER_DIR}/third_party/tensorrtbuffer")
find_path(TENSORRT_INCLUDE_DIR NvInfer.h
  HINTS /usr/include/aarch64-linux-gnu /usr/include/x86_64-linux-gnu
        /usr/include /usr/local/TensorRT/include)
find_library(NVINFER_LIBRARY nvinfer REQUIRED)
find_library(NVONNXPARSER_LIBRARY nvonnxparser REQUIRED)

add_executable(matcher_smoke
  matcher_smoke.cpp
  "${DPL_DIR}/super_point.cpp"
  "${DPL_DIR}/light_glue.cpp"
  "${TRTBUFFER_DIR}/src/logger.cpp")
target_include_directories(matcher_smoke PRIVATE
  "${MATCHER_DIR}/include"
  "${MATCHER_DIR}/third_party/dpl"
  "${TRTBUFFER_DIR}/include"
  "${MATCHER_DIR}/../camera_model/include"
  "${TENSORRT_INCLUDE_DIR}"
  ${OpenCV_INCLUDE_DIRS})
target_link_libraries(matcher_smoke PRIVATE
  Eigen3::Eigen
  ${OpenCV_LIBS}
  CUDA::cudart
  ${NVINFER_LIBRARY}
  ${NVONNXPARSER_LIBRARY})
target_compile_options(matcher_smoke PRIVATE -O3 -Wall -Wextra)
