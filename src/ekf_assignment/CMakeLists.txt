cmake_minimum_required(VERSION 3.8)
project(ekf_assignment)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch models worlds rviz data urdf
  DESTINATION share/${PROJECT_NAME}
)

# ekf_localization.py must be installed alongside ekf_node.py because ekf_node
# imports it from its own directory.
install(
  PROGRAMS
    scripts/ekf_localization.py
    scripts/aruco_detector_node.py
    scripts/noisy_odom_node.py
    scripts/gt_pose_node.py
    scripts/ekf_node.py
    scripts/ekf_viz_node.py
    scripts/record_dataset.py
    scripts/evaluate.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
