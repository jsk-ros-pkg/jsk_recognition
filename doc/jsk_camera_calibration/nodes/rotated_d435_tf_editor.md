# rotated_d435_tf_editor

## What Is This

The ROS 2 editor and `rotated_d435_tf_publisher` share an optical pose
with the automatic calibration node. The publisher computes the mount
pose from the desired optical pose and the mount-to-optical TF. It updates
the fixed joint origin in the running `robot_state_publisher` parameter
`robot_description`. The URDF on disk and the incoming cloud remain unchanged.

## Sample

```bash
ros2 launch jsk_camera_calibration rotated_d435_tf_editor.launch.py
```

The default `use_rviz:=false` keeps your existing MoveIt RViz window.
For manual editing, enable or add an **InteractiveMarkers** display with
the namespace `/rotated_d435_tf/interactive_marker`. Pass `use_rviz:=true`
to open a dedicated RViz window.

Use the RViz **Interact** tool to drag the axes and rings. Right-click
the blue camera marker and select **Save transform** to persist the pose.

Every drag changes the live optical TF. Stopping the editor leaves the
last mount pose in the running robot state publisher. To undo unsaved
edits, relaunch with the previous saved file or restart the robot state
publisher with the original model.

## Topics and Frames

* The editor publishes and subscribes to `/rotated_d435_tf/update_transform`
  (`geometry_msgs/msg/TransformStamped`, reliable, transient local). The
  publisher subscribes to the same updates.
* The preview on `/tf` defaults to
  `torso_link -> d435_depth_optical_frame_rotated` at 30 Hz. Only the robot
  state publisher updates the fixed mount on `/tf_static`. The camera
  driver must provide `d435_link -> d435_depth_optical_frame`.
* RViz displays the original `/head_camera/d435/depth/color/points` and
  the robot model from `/robot_description`.

## Parameters

* `transform_file` defaults to
  `$XDG_CONFIG_HOME/g1_moveit_ik/rotated_d435_tf.json` for compatibility.
  The fallback configuration directory is `~/.config`. If the file is
  absent, the current optical TF seeds the editor. The version 1 JSON
  stores the parent and preview frame names, translation in metres and
  a quaternion in XYZW order.
* Use the same path with `transform_file:=/path/to/pose.json` in the launch
  and `--transform-file /path/to/pose.json` in the fitter to keep a separate
  calibration.
* Set `parent_frame`, `camera_mount_joint` (default `d435_joint`),
  `camera_mount_frame`, `source_frame` and `target_frame` for the robot.
  Set `robot_state_publisher_node` for the parameter server and
  `apply_rate_hz` to limit updates (default 2 Hz).

## Check the Result

Print the source and preview poses in both the parent and the display
frame. For robots without `pelvis`, override the display frame.

```bash
ros2 run jsk_camera_calibration check_rotated_d435_tf --ros-args -p display_frame:=torso_link
```
