cmake_minimum_required(VERSION 2.8.3)
project(loose_vpr_fusion)
set(CMAKE_CXX_STANDARD 14)
find_package(catkin REQUIRED COMPONENTS loose_vpr_common roscpp std_msgs geometry_msgs nav_msgs sensor_msgs tf2_ros vpr_loose_msgs)
find_package(Eigen3 REQUIRED)
find_package(Ceres REQUIRED)
catkin_package(
  INCLUDE_DIRS include
  LIBRARIES loose_vpr_fusion_core loose_vpr_geographic
  CATKIN_DEPENDS loose_vpr_common roscpp std_msgs geometry_msgs nav_msgs sensor_msgs tf2_ros vpr_loose_msgs
)
include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${CERES_INCLUDE_DIRS}
  third_party/GeographicLib/include
)
add_library(loose_vpr_geographic
  third_party/GeographicLib/src/LocalCartesian.cpp
  third_party/GeographicLib/src/Geocentric.cpp
  third_party/GeographicLib/src/Math.cpp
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
target_link_libraries(loose_vpr_fusion_core
  ${catkin_LIBRARIES}
  ${CERES_LIBRARIES}
  loose_vpr_geographic
)
add_dependencies(loose_vpr_fusion_core ${catkin_EXPORTED_TARGETS})

add_executable(loose_vpr_fusion_node
  src/loose_vpr_fusion_node.cpp
  src/loose_vpr_fusion.cpp
  src/fusion_diagnostics.cpp
  src/fusion_recovery_runtime.cpp
)
target_link_libraries(loose_vpr_fusion_node
  loose_vpr_fusion_core
  ${catkin_LIBRARIES}
)
add_dependencies(loose_vpr_fusion_node ${catkin_EXPORTED_TARGETS})

if(CATKIN_ENABLE_TESTING)
  find_package(rostest REQUIRED)
  catkin_add_gtest(loose_vpr_fusion_unit_tests
    test/fusion_core_test.cpp
  )
  if(TARGET loose_vpr_fusion_unit_tests)
    target_link_libraries(loose_vpr_fusion_unit_tests
      loose_vpr_fusion_core
      ${catkin_LIBRARIES}
    )
    add_dependencies(loose_vpr_fusion_unit_tests ${catkin_EXPORTED_TARGETS})
  endif()
  add_rostest_gtest(loose_vpr_fusion_runtime_tests
    test/fusion_recovery_runtime.test
    test/fusion_recovery_runtime_test.cpp
    test/fusion_config_recovery_test.cpp
    src/loose_vpr_fusion.cpp
    src/fusion_diagnostics.cpp
    src/fusion_recovery_runtime.cpp
  )
  if(TARGET loose_vpr_fusion_runtime_tests)
    target_link_libraries(loose_vpr_fusion_runtime_tests
      loose_vpr_fusion_core
      ${catkin_LIBRARIES}
    )
    add_dependencies(loose_vpr_fusion_runtime_tests ${catkin_EXPORTED_TARGETS})
  endif()
endif()

catkin_install_python(PROGRAMS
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
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS loose_vpr_fusion_node loose_vpr_fusion_core loose_vpr_geographic
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)
install(PROGRAMS
  scripts/record_fusion_inputs.sh
  scripts/replay_fusion_case.sh
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
