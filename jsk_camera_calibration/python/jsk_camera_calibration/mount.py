"""Convert an optical-frame calibration into a fixed URDF mount pose."""

import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .transforms import normalize_quaternion, normalized_frame


def transform_matrix(transform):
    translation = transform.transform.translation
    rotation = transform.transform.rotation
    matrix = np.eye(4)
    matrix[:3, 3] = [translation.x, translation.y, translation.z]
    if not np.isfinite(matrix).all():
        raise ValueError("transform translation must be finite")
    matrix[:3, :3] = Rotation.from_quat(
        normalize_quaternion((rotation.x, rotation.y, rotation.z, rotation.w))
    ).as_matrix()
    return matrix


def same_transform_pose(first, second, tolerance=1.0e-7):
    first_matrix = transform_matrix(first)
    second_matrix = transform_matrix(second)
    return matrices_match(first_matrix, second_matrix, tolerance)


def matrices_match(first, second, tolerance=1.0e-7):
    distance = np.linalg.norm(first[:3, 3] - second[:3, 3])
    angle = Rotation.from_matrix(first[:3, :3].T @ second[:3, :3]).magnitude()
    return distance <= tolerance and angle <= tolerance


def update_camera_mount(description, joint_name, parent_frame, mount_frame,
                        corrected_pose, mount_to_optical, frame_prefix=""):
    parent = normalized_frame(parent_frame)
    mount = normalized_frame(mount_frame)
    if normalized_frame(corrected_pose.header.frame_id) != parent:
        raise ValueError("calibration parent does not match the mount parent")
    if normalized_frame(mount_to_optical.header.frame_id) != mount:
        raise ValueError("optical offset must be expressed in the camera mount frame")
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    try:
        robot = ET.fromstring(description, parser=parser)
    except ET.ParseError as error:
        raise ValueError(f"invalid robot_description XML: {error}") from error
    if robot.tag != "robot":
        raise ValueError("robot_description must have a robot root element")
    joints = [joint for joint in robot.findall("joint")
              if joint.get("name") == joint_name]
    if len(joints) != 1 or joints[0].get("type") != "fixed":
        raise ValueError(f"expected exactly one fixed joint named {joint_name!r}")
    joint = joints[0]
    parent_element = joint.find("parent")
    child_element = joint.find("child")
    if parent_element is None or child_element is None:
        raise ValueError(f"joint {joint_name!r} has no parent or child")
    actual_parent = normalized_frame(frame_prefix + parent_element.get("link", ""))
    actual_child = normalized_frame(frame_prefix + child_element.get("link", ""))
    if (actual_parent, actual_child) != (parent, mount):
        raise ValueError(
            f"joint {joint_name!r} connects {actual_parent} -> {actual_child}, "
            f"expected {parent} -> {mount}"
        )

    desired = transform_matrix(corrected_pose) @ np.linalg.inv(
        transform_matrix(mount_to_optical)
    )
    origin = joint.find("origin")
    existing = np.eye(4)
    if origin is not None:
        xyz = tuple(float(value) for value in origin.get("xyz", "0 0 0").split())
        rpy = tuple(float(value) for value in origin.get("rpy", "0 0 0").split())
        if len(xyz) != 3 or len(rpy) != 3 or not np.isfinite(xyz + rpy).all():
            raise ValueError(f"joint {joint_name!r} has an invalid origin")
        existing[:3, 3] = xyz
        existing[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    if matrices_match(existing, desired, tolerance=1.0e-10):
        return description
    if origin is None:
        origin = ET.SubElement(joint, "origin")
    origin.set("xyz", " ".join(format(value, ".17g") for value in desired[:3, 3]))
    origin.set("rpy", " ".join(
        format(value, ".17g")
        for value in Rotation.from_matrix(desired[:3, :3]).as_euler("xyz")
    ))
    return ET.tostring(robot, encoding="unicode")
