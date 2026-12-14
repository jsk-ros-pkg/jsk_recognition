"""Apply the optical pose to the camera mount and edit it in RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from jsk_camera_calibration.transforms import (
    INPUT_TOPIC, MARKER_NAMESPACE, PARENT_FRAME, SOURCE_FRAME, TARGET_FRAME, UPDATE_TOPIC,
)


def generate_launch_description():
    package = "jsk_camera_calibration"
    rviz_config = Path(get_package_share_directory(package)) / "config/rotated_d435_tf_editor.rviz"
    defaults = {
        "parent_frame": PARENT_FRAME,
        "source_frame": SOURCE_FRAME,
        "target_frame": TARGET_FRAME,
        "input_topic": INPUT_TOPIC,
        "transform_file": "",
        "update_topic": UPDATE_TOPIC,
        "interactive_marker_namespace": MARKER_NAMESPACE,
        "publish_rate_hz": "30.0",
        "robot_state_publisher_node": "/robot_state_publisher",
        "camera_mount_joint": "d435_joint",
        "camera_mount_frame": "d435_link",
        "apply_rate_hz": "2.0",
        "use_rviz": "false",
    }
    arguments = [
        DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()
    ]
    common = {
        "parent_frame": LaunchConfiguration("parent_frame"),
        "source_optical_frame": LaunchConfiguration("source_frame"),
        "target_optical_frame": LaunchConfiguration("target_frame"),
        "transform_file": ParameterValue(LaunchConfiguration("transform_file"), value_type=str),
        "update_topic": LaunchConfiguration("update_topic"),
    }
    publisher = Node(
        package=package,
        executable="rotated_d435_tf_publisher",
        output="screen",
        parameters=[common, {
            "publish_rate_hz": ParameterValue(
                LaunchConfiguration("publish_rate_hz"), value_type=float
            ),
            "robot_state_publisher_node": LaunchConfiguration("robot_state_publisher_node"),
            "camera_mount_joint": LaunchConfiguration("camera_mount_joint"),
            "camera_mount_frame": LaunchConfiguration("camera_mount_frame"),
            "apply_rate_hz": ParameterValue(
                LaunchConfiguration("apply_rate_hz"), value_type=float
            ),
        }],
    )
    namespace = LaunchConfiguration("interactive_marker_namespace")
    editor = Node(
        package=package,
        executable="rotated_d435_tf_editor",
        output="screen",
        parameters=[common, {"interactive_marker_namespace": namespace}],
    )
    # RViz stores the marker namespace in the display configuration.
    remappings = [(INPUT_TOPIC, LaunchConfiguration("input_topic"))]
    for suffix in ("/get_interactive_markers", "/update", "/feedback"):
        remappings.append((MARKER_NAMESPACE + suffix, [namespace, suffix]))
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rotated_d435_tf_rviz",
        arguments=["-d", str(rviz_config), "-f", LaunchConfiguration("parent_frame")],
        remappings=remappings,
        condition=IfCondition(LaunchConfiguration("use_rviz")),
        output="screen",
    )
    return LaunchDescription([*arguments, publisher, editor, rviz])
