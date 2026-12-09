cmake_minimum_required(VERSION 3.16)
project(ffw_isaac_bringup)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/aiw_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

# isaac/ runs under $ISAACSIM_PATH/python.sh, so it ships as data, not as a Python package.
install(DIRECTORY launch config isaac worlds DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/import_robot scripts/wait_for_sim.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # Tests import ffw_isaac_bringup and read config/ and README.md from the source tree, so a
  # stale install never hides a change under test.
  set(_env "FFW_ISAAC_BRINGUP_SRC=${CMAKE_CURRENT_SOURCE_DIR}")

  # Tier 1: pure Python contract tests.
  foreach(_t description_variants controller_contract controllers_merge launch_args
      gains_units gains_interfaces usd_cache spawn urdf_tree sensors_spec worlds)
    ament_add_pytest_test(test_${_t} test/test_${_t}.py ENV ${_env} TIMEOUT 120)
  endforeach()

  # Tier 2: ros2_control_node + mock components. Same ROS graph, so never in parallel.
  foreach(_t robot_mock_bringup swerve_mock)
    add_launch_test(test/test_${_t}.launch.py TARGET test_${_t} TIMEOUT 180 ENV ${_env})
    set_tests_properties(test_${_t} PROPERTIES LABELS mock RESOURCE_LOCK ros_graph)
  endforeach()

  # Tier 3: Isaac Sim 6.2.0 + GPU, local only (dev.sh test-sim). One Isaac at a time; each suite
  # starts its own (test/sim_harness.py).
  foreach(_t control_gate sim_topics swerve_drive odom_drift arm_tracking gripper_mimic
      scan_pipeline)
    add_launch_test(test/test_${_t}.launch.py TARGET test_${_t} TIMEOUT 400 ENV ${_env})
    set_tests_properties(test_${_t} PROPERTIES
      LABELS simulator RESOURCE_LOCK "isaac_sim;ros_graph" COST 50)
  endforeach()

  aiw_add_lint_tests()
endif()

ament_package()
