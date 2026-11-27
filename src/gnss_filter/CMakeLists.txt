cmake_minimum_required(VERSION 3.0.2)
project(gnss_filter)

find_package(catkin REQUIRED COMPONENTS
  nav_msgs
  geometry_msgs
  rosbag
  rospy
  sensor_msgs
  std_msgs
  std_srvs
)

catkin_python_setup()

catkin_package(
  CATKIN_DEPENDS geometry_msgs nav_msgs rosbag rospy sensor_msgs std_msgs std_srvs
)

catkin_install_python(PROGRAMS
  scripts/check_ekf_live.py
  scripts/evaluate_inertial_eskf.py
  scripts/eskf_position_control_node.py
  scripts/paper_position_control.py
  scripts/paper_legacy_filter.py
  scripts/paper_inertial_filter.py
  scripts/gnss_filter_node.py
  scripts/imu_position_ekf_node.py
  scripts/imu_position_eskf_node.py
  scripts/offline_imu_position_ekf.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_check_ekf_live.py)
  catkin_add_nosetests(test/test_imu_position_ekf.py)
  catkin_add_nosetests(test/test_inertial_eskf.py)
  catkin_add_nosetests(test/test_eskf_position_feedback.py)
  catkin_add_nosetests(test/test_comparison_feedback.py)
  catkin_add_nosetests(test/test_offline_imu_position_ekf.py)
endif()
