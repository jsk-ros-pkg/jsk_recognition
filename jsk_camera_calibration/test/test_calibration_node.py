from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

import calibrate_d435_tf as calibration


def test_timeout_with_a_plan_stops_the_sequence():
    node = Mock()
    node.args = SimpleNamespace(velocity_scaling=0.05, execute_retries=2)
    handle = node.move_group.send_goal_async.return_value.result.return_value
    handle.accepted = True
    result = handle.get_result_async.return_value.result.return_value
    result.status = calibration.GoalStatus.STATUS_ABORTED
    result.result.error_code.val = calibration.MoveItErrorCodes.TIMED_OUT
    result.result.planned_trajectory.joint_trajectory.points = [object()]
    config = {"group": "arm", "joints": ["elbow", "wrist"]}
    with pytest.raises(RuntimeError, match="motion failed"):
        calibration.CalibrateD435Tf.move_arm(node, config, [0.1, 0.2], "test")
    node.move_group.send_goal_async.assert_called_once()
    goal = node.move_group.send_goal_async.call_args.args[0]
    assert goal.request.group_name == "arm"
    assert goal.request.max_velocity_scaling_factor == 0.05
    assert not goal.planning_options.planning_scene_diff.allowed_collision_matrix.entry_names
    joints = goal.request.goal_constraints[0].joint_constraints
    assert [(j.joint_name, j.position) for j in joints] == [("elbow", 0.1), ("wrist", 0.2)]


@pytest.mark.parametrize("argument", [
    ["--velocity-scaling", "0"], ["--frames", "0"], ["--voxel-m", "nan"],
    ["--target-frame", "/torso_link"],
])
def test_bad_arguments_fail_before_starting_ros(argument):
    with pytest.raises(SystemExit) as exc:
        calibration._parse_args(argument)
    assert exc.value.code == 2


@pytest.mark.parametrize("eof", [False, True])
def test_stationary_preview_restores_previous_pose(monkeypatch, tmp_path, eof):
    args = calibration._parse_args([
        "--no-move", "--robot-description-file", str(tmp_path / "robot.urdf"),
        "--transform-file", str(tmp_path / "pose.json"),
    ])
    initial = np.eye(4)
    cloud = np.random.default_rng(7).random((250, 3))
    node = Mock()
    node.current_camera_transform.return_value = initial
    node.collect_camera_points.return_value = cloud
    node.model_points.return_value = cloud
    monkeypatch.setattr(calibration, "load_link_meshes", lambda *args: {"arm": cloud})
    delta = np.array([0, 0, 0, .001, 0, 0])
    monkeypatch.setattr(calibration.Fitter, "search", lambda *args: (delta, 1))
    answer = Mock(side_effect=EOFError if eof else None, return_value="")
    monkeypatch.setattr("builtins.input", answer)
    if eof:
        with pytest.raises(EOFError):
            calibration.run(node, args)
    else:
        assert calibration.run(node, args) == 0
    node.move_arm.assert_not_called()
    preview, restore = node.apply.call_args_list
    assert preview.args[0][0, 3] == .001
    assert len(restore.args) == 1
    np.testing.assert_array_equal(restore.args[0], initial)
