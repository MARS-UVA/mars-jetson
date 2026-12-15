cmake_minimum_required(VERSION 3.8)
project(robot_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config behavior_trees rviz
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/navigate_to_region.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME navigate_to_region
)
install(PROGRAMS scripts/navigation_cloud_filter.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME navigation_cloud_filter
)

install(PROGRAMS scripts/arena_markers_node.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME arena_markers_node
)
install(PROGRAMS scripts/berm_danger.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME berm_danger
)
install(FILES scripts/arena_configs.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_navigation_launch test/test_navigation_launch.py)
  ament_add_pytest_test(test_berm_danger test/test_berm_danger.py
    ENV "RMW_IMPLEMENTATION=rmw_fastrtps_cpp" "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
  ament_add_pytest_test(test_navigate_to_region test/test_navigate_to_region.py
    ENV "RMW_IMPLEMENTATION=rmw_fastrtps_cpp" "ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST")
endif()

ament_package()
