"""Read the robot model and the complete MoveIt sequence before any motion."""

import math

import yaml


def _name(value):
    return isinstance(value, str) and bool(value.strip())


def load_config(path, *, no_move=False):
    with path.open(encoding="utf-8") as stream:
        try:
            config = yaml.safe_load(stream)
        except yaml.YAMLError as error:
            raise ValueError(f"Invalid calibration YAML in {path}: {error}") from error
    if not isinstance(config, dict) or not _name(config.get("robot_description_file")):
        raise ValueError(f"{path}: expected a robot_description_file")
    links = config.get("model_links")
    if not isinstance(links, list) or not links or not all(map(_name, links)):
        raise ValueError(f"{path}: expected a list of model_links")
    if no_move:
        return config

    if not _name(config.get("group")):
        raise ValueError(f"{path}: expected a MoveIt group")
    joints = config.get("joints")
    if (not isinstance(joints, list) or not joints or not all(map(_name, joints))
            or len(set(joints)) != len(joints)):
        raise ValueError(f"{path}: expected a list of unique joint names")
    poses = config.get("poses")
    if not isinstance(poses, dict) or not poses or not all(map(_name, poses)):
        raise ValueError(f"{path}: expected a mapping of named calibration poses")
    for name, row in [("start_pose", config.get("start_pose")), *poses.items()]:
        if (not isinstance(row, list) or len(row) != len(joints)
                or not all(type(v) in (int, float) and math.isfinite(v) for v in row)):
            raise ValueError(f"{path}: {name} must specify {len(joints)} finite joint values")
    return config
