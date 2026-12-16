#!/usr/bin/env python3
"""Report the source and freely editable D435 optical poses."""

import json
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from jsk_camera_calibration.transforms import PARENT_FRAME, SOURCE_FRAME, TARGET_FRAME


def pose(transform):
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    return {
        "translation_xyz_m": [translation.x, translation.y, translation.z],
        "rotation_xyzw": [rotation.x, rotation.y, rotation.z, rotation.w],
    }


class CheckRotatedD435Tf(Node):
    def __init__(self):
        super().__init__("check_rotated_d435_tf")
        self.declare_parameter("parent_frame", PARENT_FRAME)
        self.declare_parameter("display_frame", "pelvis")
        self.declare_parameter("source_frame", SOURCE_FRAME)
        self.declare_parameter("target_frame", TARGET_FRAME)
        self.declare_parameter("timeout_sec", 10.0)
        self._buffer = Buffer()
        self._listener = TransformListener(self._buffer, self)
        self._started = time.monotonic()
        self.exit_code = 1
        self._timer = self.create_timer(0.1, self._check)

    def _check(self):
        parent = str(self.get_parameter("parent_frame").value)
        display = str(self.get_parameter("display_frame").value)
        source = str(self.get_parameter("source_frame").value)
        target = str(self.get_parameter("target_frame").value)
        timeout = float(self.get_parameter("timeout_sec").value)
        try:
            before = self._buffer.lookup_transform(parent, source, Time())
            after = self._buffer.lookup_transform(parent, target, Time())
            before_display = self._buffer.lookup_transform(display, source, Time())
            after_display = self._buffer.lookup_transform(display, target, Time())
        except TransformException as error:
            if time.monotonic() - self._started < timeout:
                return
            print(json.dumps({"ok": False, "error": str(error)}))
            self._finish(2)
            return

        result = {
            "ok": True,
            "parent_frame": parent,
            "display_frame": display,
            "source_frame": source,
            "target_frame": target,
            "source_pose_in_parent": pose(before),
            "target_pose_in_parent": pose(after),
            "source_pose_in_display": pose(before_display),
            "target_pose_in_display": pose(after_display),
            "alignment_constraint": None,
        }
        print(json.dumps(result, indent=2))
        self._finish(0)

    def _finish(self, exit_code):
        self.exit_code = exit_code
        self._timer.cancel()
        rclpy.shutdown()


def main(args=None):
    rclpy.init(args=args)
    node = CheckRotatedD435Tf()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.exit_code = 130
    finally:
        exit_code = node.exit_code
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return exit_code


if __name__ == "__main__":
    raise SystemExit(main())
