# Match the other packages when ros_environment has not set ROS_VERSION.
if("$ENV{ROS_VERSION}" STREQUAL "1" OR
   ("$ENV{ROS_VERSION}" STREQUAL "" AND NOT DEFINED AMENT_PREFIX_PATH
    AND NOT DEFINED ENV{AMENT_PREFIX_PATH}))
  # The nodes use ROS 2. Keep the ROS 1 workspace buildable on older CMake.
  cmake_minimum_required(VERSION 2.8.3)
  project(jsk_camera_calibration)
  find_package(catkin REQUIRED)
  catkin_package()
  install(FILES LICENSE DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
  return()
endif()

cmake_minimum_required(VERSION 3.8)
project(jsk_camera_calibration)
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME} PACKAGE_DIR python/${PROJECT_NAME})

foreach(script
    node_scripts/calibrate_d435_tf
    node_scripts/rotated_d435_tf_editor
    node_scripts/rotated_d435_tf_publisher
    scripts/check_rotated_d435_tf)
  get_filename_component(executable "${script}" NAME)
  install(PROGRAMS ${script}.py DESTINATION lib/${PROJECT_NAME} RENAME ${executable})
endforeach()
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE)
install(FILES LICENSE DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_camera_calibration test
    APPEND_ENV "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/node_scripts")
endif()

ament_package()
