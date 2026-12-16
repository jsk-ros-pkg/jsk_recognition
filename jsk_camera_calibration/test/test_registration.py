from pathlib import Path

import numpy as np
import pytest
from scipy.spatial.transform import Rotation
import yaml

from jsk_camera_calibration.config import load_config
from jsk_camera_calibration.registration import (
    Fitter, apply_transform, load_link_meshes, voxel_downsample,
)


def test_g1_sequence_and_reject_incomplete_goals(tmp_path):
    config = load_config(Path(__file__).parents[1] / "config/g1.yaml")
    assert list(config["poses"]) == [
        "straight", "spread", "raised", "left_high", "right_high", "lowered",
    ]
    assert config["group"] == "both_arms_with_waist"
    assert len(config["joints"]) == 18 and config["joints"][-1] == "pelvis_height_joint"
    for row in [config["start_pose"], *config["poses"].values()]:
        assert row[:3] == [0, 0, 0] and row[-1] == 0
    path = tmp_path / "robot.yaml"
    config["poses"]["lowered"].pop()
    path.write_text(yaml.safe_dump(config))
    with pytest.raises(ValueError, match="lowered"):
        load_config(path)
    assert load_config(path, no_move=True)["model_links"] == config["model_links"]


def test_relative_stl_and_first_point_per_voxel(tmp_path):
    (tmp_path / "triangle.stl").write_text(
        "solid test\nvertex 0 0 0\nvertex 1 0 0\nvertex 0 1 0\nendsolid\n"
    )
    urdf = tmp_path / "model.urdf"
    urdf.write_text("""<robot name="test">
        <link name="arm"><visual>
          <origin xyz="0 0 1"/>
          <geometry><mesh filename="triangle.stl" scale="2 1 1"/></geometry>
        </visual></link>
        <link name="finger">
          <visual><geometry><mesh filename="ignored.stl"/></geometry></visual>
        </link>
    </robot>""")
    meshes = load_link_meshes(urdf, ["^arm$"], 0.1)
    assert list(meshes) == ["arm"]
    assert np.all(meshes["arm"][:, 2] == 1)
    assert 1 < meshes["arm"][:, 0].max() <= 2
    xyz = np.array([[0.01, 0, 0], [0.02, 0, 0], [-0.01, 0, 0]])
    np.testing.assert_array_equal(voxel_downsample(xyz, 0.1), xyz[[0, 2]])


def test_known_extrinsics_from_two_poses_with_floor():
    rng = np.random.default_rng(3)
    truth = np.eye(4)
    truth[:3, :3] = Rotation.from_rotvec([.003, -.004, .005]).as_matrix()
    truth[:3, 3] = [.002, .001, -.001]
    datasets = []
    for y in (-.2, .2):
        cloud = rng.uniform(-.15, .15, (100, 3)) + [0, y, .5]
        datasets.append((apply_transform(truth, cloud), cloud))
    ground = rng.uniform(-1, 1, (80, 3))
    ground[:, 2] = 0
    floor = apply_transform(np.linalg.inv(truth), ground)
    fitter = Fitter(datasets, np.eye(4), .01, .03, [(floor, np.zeros(3), np.array([0, 0, 1]))])
    params, score = fitter.search(.025, .02, [.01, .005], seeds=1)
    assert score == 2.0
    np.testing.assert_allclose(fitter.matrix(params), truth, atol=1e-6)
    np.testing.assert_allclose(fitter.heights(params), 0, atol=1e-6)
    assert fitter.score(params, 0.01)[0] == 200
