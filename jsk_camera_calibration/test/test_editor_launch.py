from ament_index_python.packages import get_package_share_directory
from launch import LaunchContext
from launch.actions import DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def test_dedicated_rviz_is_opt_in():
    share = get_package_share_directory("jsk_camera_calibration")
    source = PythonLaunchDescriptionSource(f"{share}/launch/rotated_d435_tf_editor.launch.py")
    context = LaunchContext()
    entities = source.get_launch_description(context).entities
    for action in entities:
        if isinstance(action, DeclareLaunchArgument):
            action.execute(context)
    rviz, = [a for a in entities if isinstance(a, Node) and a.node_package == "rviz2"]
    assert not rviz.condition.evaluate(context)
    context.launch_configurations["use_rviz"] = "true"
    assert rviz.condition.evaluate(context)
