cmake_minimum_required(VERSION 3.5)

project(rosrider_gz_bringup)

find_package(ament_cmake REQUIRED)
find_package(rosrider_gz_description REQUIRED)
find_package(rosrider_gz_gazebo REQUIRED)

install(
  DIRECTORY
    launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(
  DIRECTORY
    config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(
  DIRECTORY
    bridge/
  DESTINATION share/${PROJECT_NAME}/bridge
)

install(
  DIRECTORY
    rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)

install(PROGRAMS
  scripts/fix_p_matrix.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/apriltag_localization.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/carpet_localization.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/carpet_driver.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/carpet_fusion.py
  scripts/ground_truth_map.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/odom_covariance_injector.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/imu_covariance_injector.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
