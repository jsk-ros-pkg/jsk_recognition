"""Shared persistence and validation helpers for the editable D435 TF."""

import json
import math
import os
from pathlib import Path
import tempfile

from geometry_msgs.msg import TransformStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


PARENT_FRAME = "torso_link"
SOURCE_FRAME = "d435_depth_optical_frame"
TARGET_FRAME = "d435_depth_optical_frame_rotated"
INPUT_TOPIC = "/head_camera/d435/depth/color/points"
UPDATE_TOPIC = "/rotated_d435_tf/update_transform"
MARKER_NAMESPACE = "/rotated_d435_tf/interactive_marker"
UPDATE_QOS = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)

SCHEMA_VERSION = 1
DEFAULT_FILE_NAME = "rotated_d435_tf.json"


def camera_parameters(node):
    """Declare the parameters shared by the marker and mount publisher."""
    parent = normalized_frame(node.declare_parameter("parent_frame", PARENT_FRAME).value)
    source = normalized_frame(node.declare_parameter("source_optical_frame", SOURCE_FRAME).value)
    target = normalized_frame(node.declare_parameter("target_optical_frame", TARGET_FRAME).value)
    if len({parent, source, target}) != 3:
        raise ValueError("parent, source and target frames must be distinct")
    path = resolve_transform_path(node.declare_parameter("transform_file", "").value)
    topic = node.declare_parameter("update_topic", UPDATE_TOPIC).value
    return parent, source, target, path, topic


def normalized_frame(frame_id):
    if not isinstance(frame_id, str):
        raise ValueError("frame id must be a string")
    value = frame_id.strip().lstrip("/")
    if not value or any(character.isspace() for character in value):
        raise ValueError(f"invalid frame id: {frame_id!r}")
    return value


def resolve_transform_path(configured_path):
    configured = str(configured_path).strip()
    if configured:
        return Path(configured).expanduser().absolute()
    xdg_config = os.environ.get("XDG_CONFIG_HOME", "").strip()
    root = Path(xdg_config).expanduser() if xdg_config else Path.home() / ".config"
    # Preserve the calibration shared by existing G1 clients.
    return (root / "g1_moveit_ik" / DEFAULT_FILE_NAME).absolute()


def normalize_quaternion(values):
    quaternion = tuple(float(value) for value in values)
    if len(quaternion) != 4 or not all(math.isfinite(value) for value in quaternion):
        raise ValueError("rotation_xyzw must contain four finite numbers")
    norm = math.hypot(*quaternion)
    if norm < 1.0e-12 or not math.isfinite(norm):
        raise ValueError("rotation quaternion must have finite nonzero length")
    return tuple(value / norm for value in quaternion)


def make_transform(parent_frame, child_frame, translation, rotation_xyzw):
    parent = normalized_frame(parent_frame)
    child = normalized_frame(child_frame)
    xyz = tuple(float(value) for value in translation)
    if len(xyz) != 3 or not all(math.isfinite(value) for value in xyz):
        raise ValueError("translation_xyz must contain three finite numbers")
    quaternion = normalize_quaternion(rotation_xyzw)

    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    transform.transform.translation.x = xyz[0]
    transform.transform.translation.y = xyz[1]
    transform.transform.translation.z = xyz[2]
    transform.transform.rotation.x = quaternion[0]
    transform.transform.rotation.y = quaternion[1]
    transform.transform.rotation.z = quaternion[2]
    transform.transform.rotation.w = quaternion[3]
    return transform


def normalized_transform(transform, parent_frame, child_frame):
    expected_parent = normalized_frame(parent_frame)
    expected_child = normalized_frame(child_frame)
    actual_parent = normalized_frame(transform.header.frame_id)
    actual_child = normalized_frame(transform.child_frame_id)
    if actual_parent != expected_parent or actual_child != expected_child:
        raise ValueError(
            f"expected {expected_parent} -> {expected_child}, got "
            f"{actual_parent} -> {actual_child}"
        )
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    return make_transform(
        expected_parent,
        expected_child,
        (translation.x, translation.y, translation.z),
        (rotation.x, rotation.y, rotation.z, rotation.w),
    )


def load_transform_file(path, parent_frame, child_frame):
    transform_path = Path(path)
    if transform_path.is_symlink() or not transform_path.is_file():
        raise ValueError(f"transform file is not a regular file: {transform_path}")
    with transform_path.open("r", encoding="utf-8") as stream:
        document = json.load(stream)
    if not isinstance(document, dict) or document.get("schema_version") != SCHEMA_VERSION:
        raise ValueError("unsupported transform file schema")
    if set(document) != {
        "schema_version",
        "parent_frame",
        "child_frame",
        "translation_xyz",
        "rotation_xyzw",
    }:
        raise ValueError("transform file has unexpected fields")
    expected_parent = normalized_frame(parent_frame)
    expected_child = normalized_frame(child_frame)
    actual_parent = normalized_frame(document["parent_frame"])
    actual_child = normalized_frame(document["child_frame"])
    if actual_parent != expected_parent or actual_child != expected_child:
        raise ValueError(
            f"transform file frames do not match {expected_parent} -> "
            f"{expected_child}: {actual_parent} -> {actual_child}"
        )
    for field in ("translation_xyz", "rotation_xyzw"):
        values = document[field]
        if not isinstance(values, list) or not all(type(v) in (int, float) for v in values):
            raise ValueError(f"{field} must be a list of numbers")
    return make_transform(
        actual_parent,
        actual_child,
        document["translation_xyz"],
        document["rotation_xyzw"],
    )


def save_transform_file(path, transform):
    transform_path = Path(path)
    if transform_path.is_symlink() or (transform_path.exists() and not transform_path.is_file()):
        raise ValueError(f"refusing to replace non-regular transform file: {transform_path}")
    transform_path.parent.mkdir(mode=0o700, parents=True, exist_ok=True)
    normalized = normalized_transform(
        transform,
        transform.header.frame_id,
        transform.child_frame_id,
    )
    translation = normalized.transform.translation
    rotation = normalized.transform.rotation
    document = {
        "schema_version": SCHEMA_VERSION,
        "parent_frame": normalized.header.frame_id,
        "child_frame": normalized.child_frame_id,
        "translation_xyz": [translation.x, translation.y, translation.z],
        "rotation_xyzw": [rotation.x, rotation.y, rotation.z, rotation.w],
    }

    descriptor, temporary_name = tempfile.mkstemp(
        prefix=f".{transform_path.name}.",
        dir=transform_path.parent,
        text=True,
    )
    try:
        os.chmod(temporary_name, 0o600)
        with os.fdopen(descriptor, "w", encoding="utf-8") as stream:
            json.dump(document, stream, indent=2, sort_keys=True)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        os.replace(temporary_name, transform_path)
    finally:
        try:
            os.unlink(temporary_name)
        except FileNotFoundError:
            pass
