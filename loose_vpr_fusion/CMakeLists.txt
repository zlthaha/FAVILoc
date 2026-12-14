cmake_minimum_required(VERSION 3.8)
project(loose_vpr_fusion)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 14)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Ceres REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(loose_vpr_common REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(vpr_loose_msgs REQUIRED)

add_library(loose_vpr_geographic
  third_party/GeographicLib/src/LocalCartesian.cpp
  third_party/GeographicLib/src/Geocentric.cpp
  third_party/GeographicLib/src/Math.cpp
)
target_include_directories(loose_vpr_geographic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/GeographicLib/include>
  $<INSTALL_INTERFACE:include>
)

add_library(loose_vpr_fusion_core
  src/fusion_config.cpp
  src/fusion_geodesy.cpp
  src/fusion_output.cpp
  src/fusion_pose_graph.cpp
  src/fusion_bootstrap.cpp
  src/fusion_pair_scale.cpp
  src/fusion_recovery.cpp
  src/fusion_measurement.cpp
  src/fusion_quality_evidence.cpp
  src/fusion_trajectory.cpp
)
target_include_directories(loose_vpr_fusion_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  third_party/GeographicLib/include
)
target_link_libraries(loose_vpr_fusion_core ${CERES_LIBRARIES} loose_vpr_geographic)
ament_target_dependencies(loose_vpr_fusion_core
  builtin_interfaces geometry_msgs loose_vpr_common nav_msgs rclcpp sensor_msgs
  std_msgs tf2_ros vpr_loose_msgs
)

add_executable(loose_vpr_fusion_node
  src/loose_vpr_fusion_node.cpp
  src/loose_vpr_fusion.cpp
  src/fusion_recovery_runtime.cpp
)
target_link_libraries(loose_vpr_fusion_node loose_vpr_fusion_core)
ament_target_dependencies(loose_vpr_fusion_node rclcpp)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(loose_vpr_fusion_unit_tests test/fusion_core_test.cpp)
  if(TARGET loose_vpr_fusion_unit_tests)
    target_link_libraries(loose_vpr_fusion_unit_tests loose_vpr_fusion_core)
    ament_target_dependencies(loose_vpr_fusion_unit_tests
      builtin_interfaces geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs
      vpr_loose_msgs
    )
  endif()

  ament_add_gtest(loose_vpr_fusion_runtime_tests
    test/fusion_recovery_runtime_test.cpp
    test/fusion_config_recovery_test.cpp
    src/loose_vpr_fusion.cpp
    src/fusion_recovery_runtime.cpp
  )
  if(TARGET loose_vpr_fusion_runtime_tests)
    target_link_libraries(loose_vpr_fusion_runtime_tests loose_vpr_fusion_core)
    ament_target_dependencies(loose_vpr_fusion_runtime_tests
      builtin_interfaces geometry_msgs nav_msgs rclcpp sensor_msgs std_msgs
      tf2_ros vpr_loose_msgs
    )
  endif()
endif()

install(TARGETS loose_vpr_fusion_node loose_vpr_fusion_core loose_vpr_geographic
  EXPORT export_${PROJECT_NAME}
  RUNTIME DESTINATION lib/${PROJECT_NAME}
  LIBRARY DESTINATION lib
  ARCHIVE DESTINATION lib
)
install(PROGRAMS
  scripts/compare_fusion_replays.py
  scripts/calibrate_fusion_covariance.py
  scripts/cross_dataset_covariance_report.py
  scripts/compare_geometry_models.py
  scripts/analyze_recovery_stress.py
  scripts/analyze_retrieval_recovery.py
  scripts/analyze_tracking_scale_shadow.py
  scripts/analyze_candidate_quality.py
  scripts/cross_dataset_candidate_quality.py
  scripts/replay_fusion_inputs.py
  scripts/verify_fusion_input_bag.py
  scripts/generate_mavros_ecef_tum.py
  scripts/record_fusion_inputs.sh
  scripts/replay_fusion_case.sh
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

ament_export_include_directories(include)
ament_export_libraries(loose_vpr_fusion_core loose_vpr_geographic)
ament_export_dependencies(
  builtin_interfaces geometry_msgs loose_vpr_common nav_msgs rclcpp sensor_msgs
  std_msgs tf2_ros vpr_loose_msgs
)
ament_package()
