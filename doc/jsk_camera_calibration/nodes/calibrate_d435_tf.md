# calibrate_d435_tf

## What Is This

This ROS 2 node estimates one camera-to-robot transform across multiple
poses. It samples the selected URDF visual meshes, places them with TF
and fits the camera points to them with a bounded, robust iterative closest
point search. Keep the robot still during each capture. Each capture uses
the latest link TF after the motion has settled.

## Subscribing Topic

* `/head_camera/d435/depth/color/points` (`sensor_msgs/msg/PointCloud2`)

  XYZ data in `d435_depth_optical_frame` with sensor data QoS. Each pose
  collects ten clouds and keeps the first point per 5 mm voxel by default.

## Publishing Topic

* `/rotated_d435_tf/update_transform` (`geometry_msgs/msg/TransformStamped`)

  The preview, accepted result or previous pose on cancellation. Start
  `rotated_d435_tf_editor.launch.py` before running the fit.

## Sample

Fit the current pose without sending MoveIt goals.

```bash
ros2 run jsk_camera_calibration calibrate_d435_tf --no-move
```

For a multi-pose fit, start MoveIt and verify the group's joint order,
targets and workspace clearance before pressing Enter. **Omitting
`--no-move` enables robot motion.** The supplied G1 profile uses MoveIt's
`/move_action` with collision checking, both arms, a straight waist and
`pelvis_height_joint` held at zero. After collecting the poses, the node
returns to the configured start pose before fitting.

```bash
ros2 run jsk_camera_calibration calibrate_d435_tf
ros2 run jsk_camera_calibration calibrate_d435_tf --poses straight raised
```

Inspect the inlier counts, RMS distances and point cloud in RViz. Press
Enter to restore the previous pose or type `y` to save. Near a search limit
the interactive prompt requires `save`. Review those fits before accepting
them. The default limits are 10 cm of translation and 30 degrees of rotation.
The `--yes` switch skips the save prompt. The separate `--no-wait` switch
skips the motion prompt.

## Parameters

* `--config` selects a YAML file. The installed `config/g1.yaml` lists
  the URDF, visual link patterns, MoveIt group, ordered joint names,
  start pose and six measurement poses. The default URDF is supplied by
  the external `g1_hardware` package. Build and tests run without that package.
* `--robot-description-file` and `--model-links` override the URDF and link
  patterns. Visual meshes must be binary or ASCII STL. Relative paths are
  resolved from the URDF directory. `package://` and `file://` URIs also work.
  With `--no-move` a custom YAML needs only `robot_description_file` and
  `model_links`.
* Set `--input-topic`, `--parent-frame`, `--source-frame`, `--target-frame`,
  `--update-topic` and `--transform-file` to match the editor launch.
* `--reference-check` measures the floor under the G1 soles when visible.
  `--use-reference` includes it in the objective. `--compare-reference`
  computes both variants and lets you switch with `f` and `n`. Without
  usable floor data, both variants use the arm fit.
* Run `ros2 run jsk_camera_calibration calibrate_d435_tf --help` for
  sampling, motion and search limits.
