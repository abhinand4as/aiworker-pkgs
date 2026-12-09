cmake_minimum_required(VERSION 3.16)
project(ffw_isaac_moveit_config)

include(${CMAKE_CURRENT_SOURCE_DIR}/../../cmake/aiw_common.cmake)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
install(FILES .setup_assistant DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/wait_for_controllers.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)

  # Tests read config/ and README.md from the source tree, so a stale install never hides a change
  # under test. The simulator suite reuses ffw_isaac_bringup's test harness, which is not
  # installed: it is read from the sibling source package.
  set(_env "FFW_ISAAC_MOVEIT_CONFIG_SRC=${CMAKE_CURRENT_SOURCE_DIR}"
    "FFW_ISAAC_BRINGUP_SRC=${CMAKE_CURRENT_SOURCE_DIR}/../ffw_isaac_bringup")

  # Tier 1: pure Python contract tests.
  foreach(_t srdf_contract launch_args)
    ament_add_pytest_test(test_${_t} test/test_${_t}.py ENV ${_env} TIMEOUT 120)
  endforeach()

  # Tier 2: ros2_control_node + mock components + move_group.
  add_launch_test(test/test_moveit_mock_execute.launch.py TARGET test_moveit_mock_execute
    TIMEOUT 240 ENV ${_env})
  set_tests_properties(test_moveit_mock_execute PROPERTIES LABELS mock RESOURCE_LOCK ros_graph)

  # Tier 3: Isaac Sim 6.2.0 + GPU, local only (dev.sh test-sim).
  add_launch_test(test/test_moveit_execute.launch.py TARGET test_moveit_execute
    TIMEOUT 600 ENV ${_env})
  set_tests_properties(test_moveit_execute PROPERTIES
    LABELS simulator RESOURCE_LOCK "isaac_sim;ros_graph" COST 50)

  aiw_add_lint_tests()
endif()

ament_package()
