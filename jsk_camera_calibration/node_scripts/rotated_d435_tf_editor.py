#!/usr/bin/env python3
"""Edit and persist the rotated D435 pose with an RViz interactive marker."""

import copy
import math

from geometry_msgs.msg import Pose, TransformStamped
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from interactive_markers.menu_handler import MenuHandler
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import InteractiveMarker
from visualization_msgs.msg import InteractiveMarkerControl
from visualization_msgs.msg import InteractiveMarkerFeedback
from visualization_msgs.msg import Marker

from jsk_camera_calibration.transforms import (
    MARKER_NAMESPACE, UPDATE_QOS, camera_parameters, load_transform_file, make_transform,
    normalized_transform, save_transform_file,
)


class RotatedD435TfEditor(Node):
    """Expose the target optical-frame pose as a six-DOF interactive marker."""

    def __init__(self):
        super().__init__("rotated_d435_tf_editor")
        (self._parent, self._source, self._target,
         self._transform_path, update_topic) = camera_parameters(self)
        server_namespace = self.declare_parameter(
            "interactive_marker_namespace", MARKER_NAMESPACE
        ).value.rstrip("/")

        self._publisher = self.create_publisher(
            TransformStamped, update_topic, UPDATE_QOS
        )
        # Follow transforms published by other tools (e.g. calibrate_d435_tf)
        # so the marker always shows the transform currently being applied.
        self._subscription = self.create_subscription(
            TransformStamped, update_topic, self._on_external_update, UPDATE_QOS
        )
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._server = InteractiveMarkerServer(self, server_namespace)
        self._menu = MenuHandler()
        self._menu.insert("Save transform", callback=self._save_feedback)
        self._pose = None
        self._timer = self.create_timer(0.2, self._initialize_marker)

    def _initialize_marker(self):
        transform = None
        if self._transform_path.exists():
            try:
                transform = load_transform_file(
                    self._transform_path, self._parent, self._target
                )
            except (OSError, ValueError) as error:
                self.get_logger().error(
                    f"Cannot load saved D435 transform: {error}",
                    throttle_duration_sec=5.0,
                )
                return

        if transform is None:
            for candidate in (self._target, self._source):
                try:
                    transform = self._buffer.lookup_transform(
                        self._parent,
                        candidate,
                        Time(),
                        timeout=Duration(seconds=0.0),
                    )
                    break
                except TransformException:
                    continue
        if transform is None:
            self.get_logger().info(
                f"Waiting for {self._parent} -> {self._source} to seed the marker",
                throttle_duration_sec=5.0,
            )
            return

        self._pose = self._pose_from_transform(transform)
        marker = self._make_marker()
        self._server.insert(marker, feedback_callback=self._process_feedback)
        self._menu.apply(self._server, marker.name)
        self._server.applyChanges()
        self._timer.cancel()
        self._publish_pose(self._pose)
        self.get_logger().info(
            "D435 TF interactive marker is ready; right-click it and select "
            "'Save transform' to persist the current pose"
        )

    def _on_external_update(self, transform):
        if self._pose is None:
            return
        try:
            transform = normalized_transform(transform, self._parent, self._target)
        except ValueError:
            return
        pose = self._pose_from_transform(transform)
        if self._same_pose(pose, self._pose):
            return
        self._pose = pose
        # Zero stamp = "latest TF" in RViz; an old creation stamp makes RViz
        # fail the TF lookup and hide the marker.
        header = Header()
        header.frame_id = self._parent
        self._server.setPose("rotated_d435_tf", copy.deepcopy(pose), header)
        self._server.applyChanges()
        self.get_logger().info("Marker moved to an externally published D435 transform")

    @staticmethod
    def _same_pose(first, second):
        values = (
            (first.position.x, second.position.x),
            (first.position.y, second.position.y),
            (first.position.z, second.position.z),
            (first.orientation.x, second.orientation.x),
            (first.orientation.y, second.orientation.y),
            (first.orientation.z, second.orientation.z),
            (first.orientation.w, second.orientation.w),
        )
        return all(abs(a - b) < 1.0e-7 for a, b in values)

    @staticmethod
    def _pose_from_transform(transform):
        result = Pose()
        translation = transform.transform.translation
        result.position.x = translation.x
        result.position.y = translation.y
        result.position.z = translation.z
        result.orientation = copy.deepcopy(transform.transform.rotation)
        return result

    def _make_marker(self):
        marker = InteractiveMarker()
        marker.header.frame_id = self._parent
        marker.name = "rotated_d435_tf"
        marker.description = self._target
        marker.scale = 0.25
        marker.pose = copy.deepcopy(self._pose)

        body = Marker()
        body.type = Marker.CUBE
        body.scale.x = 0.10
        body.scale.y = 0.07
        body.scale.z = 0.05
        body.color.r = 0.15
        body.color.g = 0.55
        body.color.b = 1.0
        body.color.a = 0.75
        body_control = InteractiveMarkerControl()
        body_control.name = "camera_body"
        body_control.always_visible = True
        body_control.interaction_mode = InteractiveMarkerControl.BUTTON
        body_control.markers.append(body)
        marker.controls.append(body_control)

        half = math.sqrt(0.5)
        axes = (
            ("x", (half, half, 0.0, 0.0)),
            ("y", (half, 0.0, 0.0, half)),
            ("z", (half, 0.0, half, 0.0)),
        )
        for axis, (w, x, y, z) in axes:
            for prefix, mode in (
                ("rotate", InteractiveMarkerControl.ROTATE_AXIS),
                ("move", InteractiveMarkerControl.MOVE_AXIS),
            ):
                control = InteractiveMarkerControl()
                control.name = f"{prefix}_{axis}"
                control.orientation.w = w
                control.orientation.x = x
                control.orientation.y = y
                control.orientation.z = z
                control.interaction_mode = mode
                marker.controls.append(control)
        return marker

    def _process_feedback(self, feedback):
        if feedback.event_type not in (
            InteractiveMarkerFeedback.POSE_UPDATE,
            InteractiveMarkerFeedback.MOUSE_UP,
        ):
            return
        self._publish_pose(feedback.pose)

    def _save_feedback(self, feedback):
        self._publish_pose(feedback.pose, save=True)

    def _publish_pose(self, pose, *, save=False):
        xyz, q = pose.position, pose.orientation
        try:
            transform = make_transform(
                self._parent, self._target, (xyz.x, xyz.y, xyz.z), (q.x, q.y, q.z, q.w)
            )
            if save:
                save_transform_file(self._transform_path, transform)
                self.get_logger().info(f"Saved D435 transform to {self._transform_path}")
        except (OSError, ValueError) as error:
            self.get_logger().error(f"Cannot apply D435 marker feedback: {error}")
            return
        self._pose = self._pose_from_transform(transform)
        transform.header.stamp = self.get_clock().now().to_msg()
        self._publisher.publish(transform)

    def shutdown(self):
        if self._server is not None:
            self._server.shutdown()
            self._server = None


def main(args=None):
    rclpy.init(args=args)
    node = RotatedD435TfEditor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.shutdown()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
