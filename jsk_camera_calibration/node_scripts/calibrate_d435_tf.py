#!/usr/bin/env python3
"""Fit a camera optical frame to robot meshes and preview it in RViz."""

from __future__ import annotations

import argparse
import math
from pathlib import Path
import re
import sys
import time
import xml.etree.ElementTree as ET

from action_msgs.msg import GoalStatus
from ament_index_python.packages import PackageNotFoundError, get_package_share_directory
from geometry_msgs.msg import TransformStamped
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
from moveit_msgs.msg import RobotState
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import PointCloud2
import sensor_msgs_py.point_cloud2 as point_cloud2
from tf2_ros import Buffer, TransformException, TransformListener

from jsk_camera_calibration.config import load_config
from jsk_camera_calibration.mount import transform_matrix
from jsk_camera_calibration.registration import (
    Fitter, apply_transform, load_link_meshes, resolve_path, voxel_downsample,
)
from jsk_camera_calibration.transforms import (
    INPUT_TOPIC, PARENT_FRAME, SOURCE_FRAME, TARGET_FRAME, UPDATE_QOS, UPDATE_TOPIC,
    load_transform_file, make_transform, normalized_frame, resolve_transform_path,
    save_transform_file,
)


class CalibrateD435Tf(Node):

    def __init__(self, args) -> None:
        super().__init__("calibrate_d435_tf")
        self.args = args
        self.tf_buffer = Buffer(cache_time=Duration(seconds=10.0))
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.clouds: list[PointCloud2] = []
        self.collecting = False
        self.create_subscription(
            PointCloud2, args.input_topic, self._on_cloud, qos_profile_sensor_data
        )
        if not args.no_move:
            self.move_group = ActionClient(self, MoveGroup, "/move_action")
        self.update_publisher = self.create_publisher(
            TransformStamped,
            args.update_topic,
            UPDATE_QOS,
        )

    def _on_cloud(self, message: PointCloud2) -> None:
        if self.collecting and len(self.clouds) < self.args.frames:
            self.clouds.append(message)

    def spin_until(self, condition, timeout: float, description: str) -> None:
        deadline = time.monotonic() + timeout
        while not condition():
            if time.monotonic() > deadline:
                raise RuntimeError(f"Timed out waiting for {description}.")
            rclpy.spin_once(self, timeout_sec=0.05)

    # -- arm motion ------------------------------------------------------

    def move_arm(self, config, positions, label: str) -> None:
        """Plan and execute one joint goal with MoveIt collision checking."""
        goal = MoveGroup.Goal()
        request = goal.request
        request.group_name = config["group"]
        request.num_planning_attempts = 10
        request.allowed_planning_time = 10.0
        request.max_velocity_scaling_factor = self.args.velocity_scaling
        request.max_acceleration_scaling_factor = self.args.velocity_scaling
        constraints = Constraints()
        for name, position in zip(config["joints"], positions):
            joint = JointConstraint()
            joint.joint_name = name
            joint.position = float(position)
            joint.tolerance_above = 0.01
            joint.tolerance_below = 0.01
            joint.weight = 1.0
            constraints.joint_constraints.append(joint)
        request.goal_constraints = [constraints]
        request.start_state = RobotState()
        request.start_state.is_diff = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True

        self.spin_until(self.move_group.server_is_ready, 15.0, "/move_action")
        for attempt in range(1, self.args.execute_retries + 1):
            self.get_logger().warning(f"Moving {label} (attempt {attempt}).")
            handle_future = self.move_group.send_goal_async(goal)
            self.spin_until(handle_future.done, 30.0, f"{label} goal response")
            handle = handle_future.result()
            if handle is None or not handle.accepted:
                raise RuntimeError(f"MoveGroup rejected the {label} calibration goal.")
            result_future = handle.get_result_async()
            try:
                self.spin_until(result_future.done, math.inf, f"{label} motion")
            except KeyboardInterrupt:
                cancel = handle.cancel_goal_async()
                self.spin_until(cancel.done, 3.0, f"{label} cancellation")
                raise
            wrapped = result_future.result()
            code = wrapped.result.error_code.val
            if wrapped.status == GoalStatus.STATUS_SUCCEEDED and code == MoveItErrorCodes.SUCCESS:
                return
            if code == MoveItErrorCodes.CONTROL_FAILED:
                # The start state may have moved beyond MoveIt's allowed tolerance.
                self.get_logger().warning(
                    f"{label}: CONTROL_FAILED, settling {self.args.settle_sec:.1f} s "
                    "before replanning."
                )
                self.settle()
                continue
            raise RuntimeError(
                f"{label} calibration motion failed (status {wrapped.status}, error {code})."
            )
        raise RuntimeError(
            f"{label}: still CONTROL_FAILED after {self.args.execute_retries} attempts; "
            "the arm joints keep moving between planning and execution."
        )

    def settle(self) -> None:
        end = time.monotonic() + self.args.settle_sec
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    # -- data ------------------------------------------------------------

    def collect_camera_points(self) -> np.ndarray:
        """Merge filtered camera-local XYZ frames, then keep one point per voxel."""
        self.clouds.clear()
        self.collecting = True
        self.spin_until(
            lambda: len(self.clouds) >= self.args.frames, 30.0,
            f"{self.args.frames} clouds on {self.args.input_topic}",
        )
        self.collecting = False
        frames = {normalized_frame(cloud.header.frame_id) for cloud in self.clouds}
        if frames != {self.args.source_frame}:
            raise ValueError(f"Expected clouds in {self.args.source_frame}, got {sorted(frames)}")
        stacked = []
        for cloud in self.clouds:
            xyz = point_cloud2.read_points_numpy(
                cloud, field_names=("x", "y", "z"), skip_nans=True
            ).astype(float)
            xyz = xyz[np.isfinite(xyz).all(axis=1)]
            depth = np.linalg.norm(xyz, axis=1)
            stacked.append(xyz[(depth > 0.1) & (depth < self.args.max_depth_m)])
        return voxel_downsample(np.vstack(stacked), self.args.voxel_m)

    def model_points(self, meshes: dict[str, np.ndarray]) -> np.ndarray:
        """Place selected link-local mesh samples in the parent frame using latest TF."""
        parent = self.args.parent_frame
        # A blocking lookup would starve this node's single-threaded TF listener.
        try:
            self.spin_until(
                lambda: all(self.tf_buffer.can_transform(parent, link, Time()) for link in meshes),
                3.0, f"selected model links in {parent}",
            )
        except RuntimeError:
            missing = [
                link for link in meshes if not self.tf_buffer.can_transform(parent, link, Time())
            ]
            self.get_logger().warning(f"No TF for model links: {', '.join(missing)}")
        placed = []
        for link, points in meshes.items():
            try:
                transform = self.tf_buffer.lookup_transform(parent, link, Time())
            except TransformException:
                continue
            placed.append(apply_transform(transform_matrix(transform), points))
        if not placed:
            raise RuntimeError(f"No selected model link TF is available from {parent}.")
        return np.vstack(placed)

    def floor_points(self, camera_points, initial, feet, legs, arm_model, search_m):
        """Floor points near the plane under both soles, away from the robot."""
        if not feet:
            return None
        soles, leg_points = [], []
        for link, points in feet.items():
            try:
                transform = self.tf_buffer.lookup_transform(self.args.parent_frame, link, Time())
            except TransformException:
                return None
            placed = apply_transform(transform_matrix(transform), points)
            soles.append(placed[placed[:, 2] < placed[:, 2].min() + 0.004])
        for link, points in legs.items():
            try:
                transform = self.tf_buffer.lookup_transform(self.args.parent_frame, link, Time())
            except TransformException:
                continue
            leg_points.append(apply_transform(transform_matrix(transform), points))
        sole = np.vstack(soles)
        center = sole.mean(axis=0)
        normal = np.linalg.svd(sole - center, full_matrices=False)[2][-1]
        normal = normal if normal[2] > 0 else -normal

        world = apply_transform(initial, camera_points)
        keep = np.abs((world - center) @ normal) < search_m
        robot = np.vstack(leg_points + [arm_model])
        distance, _ = cKDTree(robot).query(world[keep])
        floor = camera_points[keep][distance > 0.06]
        floor = voxel_downsample(floor, 0.02)
        if len(floor) < 200:
            return None
        if len(floor) > 3000:
            floor = floor[np.random.default_rng(0).choice(len(floor), 3000, replace=False)]
        return floor, center, normal

    def current_camera_transform(self, path: Path) -> np.ndarray:
        """Start from the transform being applied now (incl. unsaved marker edits)."""
        parent, target = self.args.parent_frame, self.args.target_frame
        try:
            self.spin_until(
                lambda: self.tf_buffer.can_transform(parent, target, Time()),
                5.0, f"{parent} -> {target}",
            )
            transform = self.tf_buffer.lookup_transform(parent, target, Time())
            self.get_logger().info("Starting from the live D435 transform on /tf.")
        except RuntimeError:
            transform = load_transform_file(path, parent, target)
            self.get_logger().warning(f"No live D435 TF; starting from {path}.")
        return transform_matrix(transform)

    def apply(self, matrix: np.ndarray, path: Path | None = None) -> None:
        """Publish the transform to the running TF publisher; save when path is given."""
        quaternion = Rotation.from_matrix(matrix[:3, :3]).as_quat()
        transform = make_transform(
            self.args.parent_frame, self.args.target_frame, matrix[:3, 3], quaternion
        )
        # With FASTDDS LARGE_DATA discovery can take seconds; publish only once
        # the TF publisher is matched, then confirm the live /tf follows.
        self.spin_until(
            lambda: self.update_publisher.get_subscription_count() > 0, 15.0,
            f"rotated_d435_tf_publisher on {self.args.update_topic}",
        )
        transform.header.stamp = self.get_clock().now().to_msg()
        self.update_publisher.publish(transform)
        self.spin_until(lambda: self._live_matches(matrix), 10.0, "the preview and optical TF")
        if path is not None:
            save_transform_file(path, transform)

    def _live_matches(self, matrix: np.ndarray) -> bool:
        try:
            for frame in (self.args.target_frame, self.args.source_frame):
                live = transform_matrix(
                    self.tf_buffer.lookup_transform(self.args.parent_frame, frame, Time())
                )
                rotation = Rotation.from_matrix(live[:3, :3] @ matrix[:3, :3].T).magnitude()
                if np.linalg.norm(live[:3, 3] - matrix[:3, 3]) >= 1.0e-4 or rotation >= 1.0e-3:
                    return False
        except TransformException:
            return False
        return True


def _report(
    label: str, fitter: Fitter, params: np.ndarray, gate: float, index: int | None = None
) -> str:
    inliers, rms = fitter.score(params, gate, index)
    total = fitter.point_count if index is None else len(fitter.datasets[index][1])
    return (
        f"{label}: inliers(<{gate * 100:.1f} cm) {inliers}/{total} "
        f"({100.0 * inliers / max(total, 1):.1f}%), RMS {rms * 1000:.1f} mm"
    )


class _HelpFormatter(
    argparse.ArgumentDefaultsHelpFormatter, argparse.RawDescriptionHelpFormatter
):
    pass


HELP_EPILOG = """\
examples:
  calibrate_d435_tf                         arms only, 6 poses (default)
  calibrate_d435_tf --poses straight        quick check with one pose
  calibrate_d435_tf --frames 5 --settle-sec 2    fewer clouds, shorter settling
  calibrate_d435_tf --reference-check       also report the reference (floor) fit
  calibrate_d435_tf --use-reference         fit arms + reference (floor) together
  calibrate_d435_tf --compare-reference     both fits on the same data, choose in RViz

reference target:
  A second, distant target that pins the camera tilt, which the arms alone
  constrain weakly.  It is OFF by default.  The only target implemented now
  is 'floor' (the plane under both soles); --reference-target is the hook for
  others such as a checkerboard later.  The old --*-floor spellings still work.
"""


def _parse_args(argv):
    parser = argparse.ArgumentParser(
        prog="calibrate_d435_tf",
        description=(
            "Fit torso_link -> d435_depth_optical_frame_rotated so the D435 cloud "
            "matches selected robot visual meshes (elbows, wrists, and hand bases "
            "by default; finger meshes excluded)."
        ),
        epilog=HELP_EPILOG,
        formatter_class=_HelpFormatter,
    )

    parser.add_argument(
        "--config", type=Path,
        default=Path(get_package_share_directory("jsk_camera_calibration")) / "config/g1.yaml",
        help="robot model, MoveIt group, joint order and poses",
    )
    motion = parser.add_argument_group("arm motion")
    motion.add_argument(
        "--poses", nargs="+", help="pose names to visit in order (default: all poses in YAML)",
    )
    motion.add_argument(
        "--no-move", action="store_true",
        help="do not move the arms; calibrate in the current pose only",
    )
    motion.add_argument(
        "--velocity-scaling", type=float, default=0.05,
        help="MoveIt velocity/acceleration scaling for the pose moves",
    )
    motion.add_argument(
        "--settle-sec", type=float, default=3.0,
        help="wait after each arm move before the next move or measurement",
    )
    motion.add_argument(
        "--execute-retries", type=int, default=5,
        help="maximum motion attempts on CONTROL_FAILED",
    )

    data = parser.add_argument_group("point cloud and meshes")
    data.add_argument(
        "--input-topic", default=INPUT_TOPIC,
        help="D435 PointCloud2 topic (original optical frame)",
    )
    data.add_argument(
        "--frames", type=int, default=10,
        help="clouds concatenated per pose before voxel downsampling",
    )
    data.add_argument(
        "--voxel-m", type=float, default=0.005,
        help="cloud voxel size; keep the first point per voxel, without averaging",
    )
    data.add_argument(
        "--max-depth-m", type=float, default=1.5, help="ignore cloud points farther away"
    )
    data.add_argument(
        "--mesh-spacing-m", type=float, default=0.004,
        help="nominal spacing controlling random sample density on selected visual meshes",
    )
    data.add_argument(
        "--crop-margin-m", type=float, default=0.05,
        help="keep cloud points within max-translation + this of the arm meshes",
    )
    data.add_argument(
        "--model-links", nargs="+", default=None,
        help="replace default fitting targets with these URDF link-name regexes",
    )
    data.add_argument(
        "--robot-description-file", default="",
        help="override the URDF path from the calibration profile",
    )

    search = parser.add_argument_group("search limits")
    search.add_argument(
        "--max-translation-m", type=float, default=0.10,
        help="never move the camera farther than this from the start",
    )
    search.add_argument(
        "--max-rotation-deg", type=float, default=30.0,
        help="never rotate the camera more than this from the start",
    )

    reference = parser.add_argument_group(
        "reference target (optional, off by default; see 'reference target' below)"
    )
    reference.add_argument(
        "--reference-target", choices=("floor",), default="floor",
        help="object used by the reference options; only 'floor' exists now",
    )
    mode = reference.add_mutually_exclusive_group()
    mode.add_argument(
        "--reference-check", "--floor-check", dest="reference_check",
        action="store_true",
        help="measure the reference and report it; the fit uses the arms only",
    )
    mode.add_argument(
        "--use-reference", "--use-floor", dest="use_reference", action="store_true",
        help="fit the arms and the reference together",
    )
    mode.add_argument(
        "--compare-reference", "--compare-floor", dest="compare_reference",
        action="store_true",
        help="fit with and without the reference on the same data; [n]/[f] to switch",
    )
    mode.add_argument(
        "--no-floor", action="store_true", help=argparse.SUPPRESS,
    )
    reference.add_argument(
        "--floor-weight", type=float, default=1.0,
        help="reference weight relative to all arm points together",
    )
    reference.add_argument(
        "--floor-search-m", type=float, default=0.25,
        help="floor: initial band around the sole plane for floor points",
    )

    io = parser.add_argument_group("TF publishing and saving")
    io.add_argument("--parent-frame", type=normalized_frame, default=PARENT_FRAME)
    io.add_argument("--source-frame", type=normalized_frame, default=SOURCE_FRAME)
    io.add_argument("--target-frame", type=normalized_frame, default=TARGET_FRAME)
    io.add_argument(
        "--update-topic", default=UPDATE_TOPIC,
        help="topic the rotated_d435_tf publisher/editor listen on",
    )
    io.add_argument(
        "--transform-file", default="",
        help="JSON to save (default: ~/.config/g1_moveit_ik/rotated_d435_tf.json)",
    )
    io.add_argument("--yes", action="store_true", help="save without asking")
    io.add_argument(
        "--no-wait", action="store_true",
        help="skip the Enter prompt; the calibration poses then move without asking",
    )
    args = parser.parse_args(argv)
    if len({args.parent_frame, args.source_frame, args.target_frame}) != 3:
        parser.error("parent, source and target frames must be distinct")
    if not 0 < args.velocity_scaling <= 1:
        parser.error("--velocity-scaling must be in (0, 1]")
    if args.frames < 1 or args.execute_retries < 1:
        parser.error("--frames and --execute-retries must be positive")
    for key in ("voxel_m", "mesh_spacing_m", "max_translation_m", "max_rotation_deg",
                "max_depth_m", "floor_search_m"):
        value = getattr(args, key)
        if not math.isfinite(value) or value <= 0:
            parser.error(f"--{key.replace('_', '-')} must be positive and finite")
    for key in ("settle_sec", "crop_margin_m", "floor_weight"):
        value = getattr(args, key)
        if not math.isfinite(value) or value < 0:
            parser.error(f"--{key.replace('_', '-')} must be non-negative and finite")
    return args


def run(node: CalibrateD435Tf, args) -> int:
    logger = node.get_logger()
    path = resolve_transform_path(args.transform_file)
    config = load_config(args.config.expanduser(), no_move=args.no_move)
    poses = ["current"] if args.no_move else args.poses or list(config["poses"])
    if not args.no_move:
        unknown = set(poses).difference(config["poses"])
        if unknown:
            raise ValueError(f"Unknown calibration poses: {sorted(unknown)}")
    urdf = resolve_path(args.robot_description_file or config["robot_description_file"])
    meshes = load_link_meshes(urdf, args.model_links or config["model_links"], args.mesh_spacing_m)
    if not meshes:
        raise ValueError(f"No matching visual meshes in {urdf}")
    logger.info(f"Loaded visual meshes for {len(meshes)} selected links from {urdf.name}.")
    reference_on = args.reference_check or args.use_reference or args.compare_reference
    if reference_on:
        feet = load_link_meshes(urdf, (r"ankle_roll_link$",), 0.004)
        legs = load_link_meshes(urdf, (r"(hip|knee|ankle)_", r"pelvis"), 0.01)

    initial = node.current_camera_transform(path)
    if not args.no_move and not args.no_wait:
        input(
            f"\nMoveIt group {config['group']} will move through {len(poses)} calibration "
            f"poses: {', '.join(poses)} and return to start_pose. "
            "Check the surroundings, then press Enter... "
        )

    datasets = []
    planes = []
    names = []
    for name in poses:
        if not args.no_move:
            node.move_arm(config, config["poses"][name], name)
            node.settle()
        camera_points = node.collect_camera_points()
        model = node.model_points(meshes)
        # Crop by distance to selected meshes under the initial camera transform.
        # This is not semantic segmentation: nearby finger/background points may
        # remain, and rotation-induced displacement is not included in the radius.
        distances, _ = cKDTree(model).query(apply_transform(initial, camera_points))
        near = camera_points[distances < args.max_translation_m + args.crop_margin_m]
        logger.info(
            f"[{name}] {len(near)} of {len(camera_points)} cloud points near "
            f"{len(model)} mesh points (frame {args.source_frame})."
        )
        if len(near) < 200:
            logger.warning(
                f"[{name}] too few cloud points near the arm meshes; pose skipped."
            )
            continue
        datasets.append((model, near))
        names.append(name)
        if not reference_on:
            continue
        floor = node.floor_points(
            camera_points, initial, feet, legs, model, args.floor_search_m
        )
        if floor is None:
            logger.warning(f"[{name}] floor not visible or feet TF missing; floor unused.")
        else:
            planes.append(floor)
            logger.info(f"[{name}] {len(floor[0])} floor points (reference).")
    if not args.no_move:
        # The fit only needs the clouds and mesh points collected above, not the pose.
        logger.info("All poses measured; returning to the start pose before fitting.")
        node.move_arm(config, config["start_pose"], "start_pose")
        node.settle()
    if not datasets:
        raise RuntimeError(
            "No pose had enough cloud points near the arm meshes; make sure the "
            "arms are inside the camera view."
        )

    limits = (args.max_translation_m, math.radians(args.max_rotation_deg))
    # The evaluator scores every result with the same metrics.  It sees the
    # floor only when a reference option collected it, so with --compare-reference
    # both fits get the same floor check whether or not they used the floor.
    evaluator = Fitter(datasets, initial, *limits, planes, args.floor_weight)
    # Default: fit selected link meshes only, without a floor reference.
    # --reference-check adds floor evaluation without changing the fit.
    if args.compare_reference:
        variants = [("no-floor", False), ("floor", True)]
    else:
        variants = [("floor", True)] if args.use_reference else [("no-floor", False)]
    if not planes and any(use for _, use in variants):
        logger.warning("No floor points were collected; the floor fit equals the arm-only fit.")

    gates = (0.06, 0.03, 0.015, 0.01)
    logger.info(_report("Before", evaluator, np.zeros(6), 0.01))
    if reference_on:
        logger.info("Before " + evaluator.floor_report(np.zeros(6)))
    results = {}
    for label, use_floor in variants:
        fitter = Fitter(
            datasets, initial, *limits, planes if use_floor else [], args.floor_weight
        )
        params, _ = fitter.search(0.025, 0.02, gates)
        results[label] = (params, _log_result(logger, label, evaluator, params, names, args))

    if args.compare_reference:
        floor_matrix = evaluator.matrix(results["floor"][0])
        plain_matrix = evaluator.matrix(results["no-floor"][0])
        gap = np.linalg.norm(floor_matrix[:3, 3] - plain_matrix[:3, 3])
        turn = Rotation.from_matrix(floor_matrix[:3, :3] @ plain_matrix[:3, :3].T).magnitude()
        logger.warning(
            f"floor vs no-floor results differ by {gap * 100:.1f} cm / "
            f"{math.degrees(turn):.2f} deg."
        )
    try:
        return _preview_and_save(node, logger, evaluator, results, initial, path, args)
    except (KeyboardInterrupt, EOFError, RuntimeError, OSError, ValueError):
        logger.warning("Preview interrupted or failed. Restoring the previous transform.")
        node.apply(initial)
        raise


def _log_result(logger, label, evaluator, params, names, args) -> bool:
    """Log one fit with the shared metrics; return True when on the search limit."""
    after = evaluator.matrix(params)
    moved = float(np.linalg.norm(params[3:]))
    turned = math.degrees(float(np.linalg.norm(params[:3])))
    # Label the lines only when two fits are compared.
    tag = f"[{label}] " if args.compare_reference else ""
    if args.compare_reference:
        logger.info(f"===== result: {label} =====")
    logger.info(_report("After ", evaluator, params, 0.01))
    if evaluator.planes:
        logger.info("After  " + evaluator.floor_report(params))
    for index, name in enumerate(names):
        logger.info(
            _report(f"  [{name}] before", evaluator, np.zeros(6), 0.01, index) + " | "
            + _report("after", evaluator, params, 0.01, index)
        )
    logger.warning(
        f"{tag}camera shift {moved * 100:.1f} cm, rotation {turned:.2f} deg "
        f"(limits {args.max_translation_m * 100:.0f} cm / {args.max_rotation_deg:.0f} deg)."
    )
    before = evaluator.initial
    old_xyz, new_xyz = before[:3, 3], after[:3, 3]
    old_rpy = Rotation.from_matrix(before[:3, :3]).as_euler("xyz", degrees=True)
    new_rpy = Rotation.from_matrix(after[:3, :3]).as_euler("xyz", degrees=True)
    delta_rpy = (new_rpy - old_rpy + 180.0) % 360.0 - 180.0
    logger.info(f"{tag}{args.parent_frame} -> {args.target_frame} (current -> new, delta):")
    for axis, old, new in zip("xyz", old_xyz, new_xyz):
        logger.info(
            f"    {axis}     {old:+.4f} -> {new:+.4f} m    ({(new - old) * 1000:+6.1f} mm)"
        )
    for axis, old, new, delta in zip(("roll", "pitch", "yaw"), old_rpy, new_rpy, delta_rpy):
        logger.info(
            f"    {axis:5s} {old:+8.2f} -> {new:+8.2f} deg  ({delta:+6.2f} deg)"
        )
    on_limit = (
        moved >= 0.98 * args.max_translation_m or turned >= 0.98 * args.max_rotation_deg
    )
    if on_limit:
        logger.error(
            f"{tag}The best fit lies on the search limit, so the true camera pose "
            "is probably outside it. Do not save; rerun with a larger "
            "--max-translation-m / --max-rotation-deg."
        )
    return on_limit


def _preview_and_save(node, logger, evaluator, results, initial, path, args) -> int:
    """Preview a result in RViz; in compare mode the operator can switch."""
    labels = list(results)
    current = labels[0]
    keys = {"f": "floor", "n": "no-floor"}
    while True:
        params, on_limit = results[current]
        # Preview: apply the result now so the cloud, TF axes, and editor
        # marker move in RViz before deciding.
        node.apply(evaluator.matrix(params))
        if args.yes:
            break
        switch = (
            " [f]=preview floor, [n]=preview no-floor," if len(labels) > 1 else ""
        )
        accept = "'save'" if on_limit else "y"
        prompt = (
            f"Previewing '{current}' in RViz.{switch} {accept}=save this, "
            "Enter=restore previous: "
        )
        answer = input(prompt).strip().lower()
        if len(labels) > 1 and answer in keys:
            current = keys[answer]
            continue
        if answer in (("save",) if on_limit else ("y", "yes")):
            break
        node.apply(initial)
        logger.warning("Not saved; restored the previous transform.")
        return 0
    node.apply(evaluator.matrix(results[current][0]), path)
    logger.warning(f"Saved and applied the '{current}' calibrated transform ({path}).")
    return 0


def main() -> None:
    args = _parse_args(rclpy.utilities.remove_ros_args(sys.argv)[1:])
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = CalibrateD435Tf(args)
    exit_code = 1
    try:
        exit_code = run(node, args)
    except KeyboardInterrupt:
        node.get_logger().warning("Interrupted.")
        exit_code = 130
    except PackageNotFoundError as error:
        node.get_logger().error(
            f"{error}. Source the robot workspace or specify --robot-description-file."
        )
    except (RuntimeError, ValueError, OSError, EOFError, re.error, ET.ParseError) as error:
        node.get_logger().error(str(error))
    finally:
        node.destroy_node()
        rclpy.shutdown()
    sys.exit(exit_code)


if __name__ == "__main__":
    main()
