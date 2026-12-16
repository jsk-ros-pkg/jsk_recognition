======================
jsk_camera_calibration
======================

Estimate the pose of an RGB-D camera from point clouds of the robot's own
arms. Review the alignment or adjust the six degrees of freedom in RViz.
The supplied profile uses a Unitree G1 with Inspire hands and a RealSense D435.

Build on ROS 2
--------------

From a workspace containing this repository under ``src/jsk_recognition``,
source ROS 2 and the workspace that provides your robot description.

.. code-block:: bash

   colcon build --packages-select jsk_camera_calibration
   source install/local_setup.bash
   ros2 launch jsk_camera_calibration rotated_d435_tf_editor.launch.py

The launch starts the editor and the TF publisher. Use the existing MoveIt
RViz window or pass ``use_rviz:=true`` to open a dedicated window.
Run the camera driver and ``robot_state_publisher`` separately.
Run only one calibration publisher per camera. The editor updates the
running robot description, which changes the camera pose seen by every
TF consumer in the ROS domain.

In a second terminal with the same setup, check the current pose and fit one
capture without moving the robot.

.. code-block:: bash

   ros2 run jsk_camera_calibration check_rotated_d435_tf
   ros2 run jsk_camera_calibration calibrate_d435_tf --no-move

The ROS 1 build installs package metadata and the license only.

.. toctree::
   :glob:
   :maxdepth: 1
   :caption: Nodes

   ./nodes/*
