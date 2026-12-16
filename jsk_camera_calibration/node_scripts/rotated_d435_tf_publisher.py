#!/usr/bin/env python3
"""Apply D435 calibration to robot_description and publish its preview frame."""

import copy
import math
import time

from geometry_msgs.msg import TransformStamped
from rcl_interfaces.msg import ParameterType
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient
from rclpy.time import Time
from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

from jsk_camera_calibration.mount import same_transform_pose, update_camera_mount
from jsk_camera_calibration.transforms import (
    UPDATE_QOS, camera_parameters, load_transform_file, normalized_frame, normalized_transform,
)


class RotatedD435TfPublisher(Node):
    """Update the authoritative camera mount while retaining the editor frame."""

    def __init__(self):
        super().__init__("rotated_d435_tf_publisher")
        (self._parent, self._source, self._target,
         self._transform_path, update_topic) = camera_parameters(self)
        publish_rate = self.declare_parameter("publish_rate_hz", 30.0).value
        if not math.isfinite(publish_rate) or not 1.0 <= publish_rate <= 100.0:
            raise ValueError("publish_rate_hz must be finite and in [1, 100]")
        self._mount = normalized_frame(
            self.declare_parameter("camera_mount_frame", "d435_link").value
        )
        self._mount_joint = self.declare_parameter("camera_mount_joint", "d435_joint").value
        remote_node = self.declare_parameter(
            "robot_state_publisher_node", "/robot_state_publisher"
        ).value
        apply_rate = self.declare_parameter("apply_rate_hz", 2.0).value
        if not math.isfinite(apply_rate) or not 0.1 <= apply_rate <= 10.0:
            raise ValueError("apply_rate_hz must be finite and in [0.1, 10]")
        if not self._mount_joint or not remote_node:
            raise ValueError("camera_mount_joint and robot_state_publisher_node are required")
        if self._target == self._mount:
            raise ValueError("the preview frame must differ from the existing camera frames")

        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._broadcaster = TransformBroadcaster(self)
        self._subscription = self.create_subscription(
            TransformStamped, update_topic, self._on_update, UPDATE_QOS
        )
        self._current = None
        self._saved_mtime_ns = None
        self._parameter_client = AsyncParameterClient(self, remote_node)
        self._parameter_future = None
        self._request_started = 0.0
        self._retry_after = 0.0
        self._awaiting_tf = None
        self._last_applied = None
        self._refresh_timer = self.create_timer(0.25, self._refresh)
        self._publish_timer = self.create_timer(
            1.0 / publish_rate, self._publish_current
        )
        self._apply_timer = self.create_timer(1.0 / apply_rate, self._apply_camera_mount)
        self.get_logger().info(
            f"Applying optical calibration through {remote_node}.robot_description "
            f"joint {self._mount_joint}; original point clouds need no relay"
        )

    def _source_matches(self, desired):
        try:
            actual = self._buffer.lookup_transform(self._parent, self._source, Time())
            return same_transform_pose(actual, desired)
        except (TransformException, ValueError):
            return False

    def _apply_camera_mount(self):
        now = time.monotonic()
        if self._parameter_future is not None:
            if now - self._request_started > 5.0:
                pending = self._parameter_future
                self._parameter_future = None
                pending.cancel()
                self._apply_failed("robot_description parameter request timed out")
            return
        if self._awaiting_tf is not None:
            if self._source_matches(self._awaiting_tf):
                self._last_applied = self._awaiting_tf
                self._awaiting_tf = None
                self.get_logger().info(
                    f"Verified calibrated {self._parent} -> {self._source}; "
                    "original point clouds now use the edited camera pose"
                )
            elif now - self._request_started > 5.0:
                self._awaiting_tf = None
                self._apply_failed("robot_description was accepted but camera TF did not match")
            else:
                return
        if self._current is None or now < self._retry_after:
            return
        if (self._last_applied is not None
                and same_transform_pose(self._current, self._last_applied)
                and self._source_matches(self._current)):
            return
        if not self._parameter_client.services_are_ready():
            self.get_logger().warning(
                "Waiting for robot_state_publisher parameter services; "
                "camera calibration has not been applied",
                throttle_duration_sec=5.0,
            )
            return
        try:
            offset = self._buffer.lookup_transform(self._mount, self._source, Time())
        except TransformException as error:
            self.get_logger().warning(
                f"Waiting for camera optical offset {self._mount} -> {self._source}: {error}",
                throttle_duration_sec=5.0,
            )
            return
        desired = copy.deepcopy(self._current)
        self._request_started = now
        self._parameter_future = self._parameter_client.get_parameters(
            ["robot_description", "frame_prefix"]
        )
        self._parameter_future.add_done_callback(
            lambda future: self._on_robot_description(future, desired, offset)
        )

    def _on_robot_description(self, future, desired, offset):
        if future is not self._parameter_future or future.cancelled():
            return
        self._parameter_future = None
        try:
            values = future.result().values
            if len(values) != 2 or values[0].type != ParameterType.PARAMETER_STRING:
                raise ValueError("robot_state_publisher has no string robot_description")
            if values[1].type not in (ParameterType.PARAMETER_STRING,
                                      ParameterType.PARAMETER_NOT_SET):
                raise ValueError("robot_state_publisher frame_prefix must be a string")
            description = values[0].string_value
            updated = update_camera_mount(
                description, self._mount_joint, self._parent, self._mount,
                desired, offset, values[1].string_value,
            )
            self._request_started = time.monotonic()
            if updated == description:
                self._awaiting_tf = desired
                return
            self._parameter_future = self._parameter_client.set_parameters_atomically(
                [Parameter("robot_description", value=updated)]
            )
            self._parameter_future.add_done_callback(
                lambda result: self._on_mount_updated(result, desired)
            )
        except Exception as error:
            self._apply_failed(str(error))

    def _on_mount_updated(self, future, desired):
        if future is not self._parameter_future or future.cancelled():
            return
        self._parameter_future = None
        try:
            result = future.result().result
            if not result.successful:
                raise ValueError(f"robot_description update rejected: {result.reason}")
            self._awaiting_tf = desired
            self._request_started = time.monotonic()
        except Exception as error:
            self._apply_failed(str(error))

    def _apply_failed(self, reason):
        self._retry_after = time.monotonic() + 2.0
        self.get_logger().error(
            f"Cannot apply camera mount calibration: {reason}",
            throttle_duration_sec=5.0,
        )

    def _refresh(self):
        if self._load_saved_if_changed():
            return
        if self._current is not None:
            return
        try:
            source = self._buffer.lookup_transform(
                self._parent,
                self._source,
                Time(),
                timeout=Duration(seconds=0.0),
            )
        except TransformException as error:
            self.get_logger().info(
                f"Waiting for {self._parent} -> {self._source}: {error}",
                throttle_duration_sec=5.0,
            )
            return

        initial = copy.deepcopy(source)
        initial.child_frame_id = self._target
        self._set_current(initial, "source optical pose seed")

    def _load_saved_if_changed(self):
        try:
            stat_result = self._transform_path.stat()
        except FileNotFoundError:
            return False
        except OSError as error:
            self.get_logger().error(
                f"Cannot inspect saved D435 transform: {error}",
                throttle_duration_sec=5.0,
            )
            return False
        if stat_result.st_mtime_ns == self._saved_mtime_ns:
            return False
        try:
            transform = load_transform_file(
                self._transform_path, self._parent, self._target
            )
        except (OSError, ValueError) as error:
            self.get_logger().error(
                f"Cannot load saved D435 transform: {error}",
                throttle_duration_sec=5.0,
            )
            return False
        self._saved_mtime_ns = stat_result.st_mtime_ns
        self._set_current(transform, "saved transform")
        return True

    def _on_update(self, transform):
        try:
            normalized = normalized_transform(
                transform, self._parent, self._target
            )
        except ValueError as error:
            self.get_logger().error(
                f"Ignoring invalid interactive D435 transform: {error}",
                throttle_duration_sec=2.0,
            )
            return
        self._set_current(normalized, "interactive marker update", log=False)

    def _set_current(self, transform, source, log=True):
        normalized = normalized_transform(transform, self._parent, self._target)
        self._current = normalized
        self._publish_current()
        if log:
            self.get_logger().info(
                f"Publishing {self._parent} -> {self._target} on /tf from {source}"
            )

    def _publish_current(self):
        if self._current is None:
            return
        output = copy.deepcopy(self._current)
        output.header.stamp = self.get_clock().now().to_msg()
        self._broadcaster.sendTransform(output)


def main(args=None):
    rclpy.init(args=args)
    node = RotatedD435TfPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
