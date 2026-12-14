import json
import xml.etree.ElementTree as ET

import numpy as np
import pytest
from scipy.spatial.transform import Rotation

from jsk_camera_calibration.mount import transform_matrix, update_camera_mount
from jsk_camera_calibration.transforms import (
    load_transform_file, make_transform, resolve_transform_path, save_transform_file,
)


def test_save_and_reload_existing_format(tmp_path, monkeypatch):
    monkeypatch.setenv("XDG_CONFIG_HOME", str(tmp_path))
    path = resolve_transform_path("")
    assert path == tmp_path / "g1_moveit_ik/rotated_d435_tf.json"
    tf = make_transform("/torso", "/preview", (0.2, 0, 0.4), (0, 0, 0, 2))
    save_transform_file(path, tf)
    assert path.stat().st_mode & 0o777 == 0o600
    assert load_transform_file(path, "torso", "preview") == tf
    data = json.loads(path.read_text())
    assert data["schema_version"] == 1
    assert data["rotation_xyzw"] == [0, 0, 0, 1]
    with pytest.raises(ValueError, match="frames"):
        load_transform_file(path, "other", "preview")

    link = tmp_path / "alias.json"
    link.symlink_to(path)
    with pytest.raises(ValueError):
        save_transform_file(resolve_transform_path(link), tf)
    tf.transform.rotation.w = 0.0
    with pytest.raises(ValueError):
        save_transform_file(path, tf)
    assert json.loads(path.read_text()) == data
    for bad in (None, "1234", [0, 1, 2, float("nan")], [0, 0, 0, 0]):
        path.write_text(json.dumps(dict(data, rotation_xyzw=bad)))
        with pytest.raises(ValueError):
            load_transform_file(path, "torso", "preview")


URDF = """<robot name="test">
  <!-- preserve me -->
  <joint name="camera" type="fixed">
    <parent link="torso"/><child link="mount"/>
    <origin xyz="1 2 3" rpy="0 0 0"/>
  </joint>
  <joint name="other" type="fixed"><origin xyz="1 2 3"/></joint>
</robot>"""


def test_update_only_fixed_mount_and_compose_optical_offset():
    desired = make_transform("r/torso", "r/preview", (.1, .2, .4), (.1, .3, .2, .9))
    offset = make_transform("r/mount", "r/optical", (.02, .01, 0), (.5, -.5, .5, .5))
    args = ("camera", "r/torso", "r/mount", desired, offset, "r/")
    updated = update_camera_mount(URDF, *args)
    robot = ET.fromstring(updated)
    origin = robot.find("joint[@name='camera']/origin")
    mount = np.eye(4)
    mount[:3, 3] = np.fromstring(origin.get("xyz"), sep=" ")
    rpy = np.fromstring(origin.get("rpy"), sep=" ")
    mount[:3, :3] = Rotation.from_euler("xyz", rpy).as_matrix()
    np.testing.assert_allclose(
        mount @ transform_matrix(offset), transform_matrix(desired), atol=1e-12
    )
    assert robot.find("joint[@name='other']/origin").get("xyz") == "1 2 3"
    assert "<!-- preserve me -->" in updated
    assert update_camera_mount(updated, *args) == updated
    for bad in (URDF.replace("fixed", "revolute"), URDF.replace("torso", "other")):
        with pytest.raises(ValueError):
            update_camera_mount(bad, *args)
