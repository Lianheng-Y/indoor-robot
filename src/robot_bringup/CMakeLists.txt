cmake_minimum_required(VERSION 3.16)
project(robot_bringup)
find_package(ament_cmake REQUIRED)
install(DIRECTORY launch config maps behavior_trees DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  scripts/indoor_scene.py
  scripts/goal_relay.py
  scripts/wasd_teleop.py
  scripts/mujoco_viewer.py
  scripts/nav2_pose_bridge.py
  scripts/startup_status.py
  DESTINATION lib/${PROJECT_NAME}
)
ament_package()

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_bringup test/test_bringup.py)
endif()
