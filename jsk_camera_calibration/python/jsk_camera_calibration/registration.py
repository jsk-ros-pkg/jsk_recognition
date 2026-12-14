"""Sample URDF visual meshes and fit one bounded camera pose across captures."""

from __future__ import annotations

import math
from pathlib import Path
import re
import struct
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def _matrix(rotation: np.ndarray, translation: np.ndarray) -> np.ndarray:
    result = np.eye(4)
    result[:3, :3] = rotation
    result[:3, 3] = translation
    return result


def apply_transform(matrix: np.ndarray, points: np.ndarray) -> np.ndarray:
    return points @ matrix[:3, :3].T + matrix[:3, 3]


def _read_stl(path: Path) -> np.ndarray:
    """Return an (N, 3, 3) triangle array from a binary or ASCII STL."""
    data = path.read_bytes()
    if len(data) >= 84:
        count = struct.unpack("<I", data[80:84])[0]
        if len(data) == 84 + 50 * count:
            record = np.dtype([
                ("normal", "<f4", 3), ("vertices", "<f4", (3, 3)), ("attr", "<u2"),
            ])
            return np.frombuffer(data, record, count, 84)["vertices"].astype(float)
    vertices = [
        [float(value) for value in line.split()[1:4]]
        for line in data.decode("ascii", errors="ignore").splitlines()
        if line.strip().startswith("vertex")
    ]
    return np.asarray(vertices, dtype=float).reshape(-1, 3, 3)


def _sample_surface(triangles: np.ndarray, spacing: float, rng) -> np.ndarray:
    """Sample by triangle area; spacing sets density, not a fixed point grid."""
    first = triangles[:, 1] - triangles[:, 0]
    second = triangles[:, 2] - triangles[:, 0]
    areas = 0.5 * np.linalg.norm(np.cross(first, second), axis=1)
    total = float(areas.sum())
    if total <= 0.0:
        return triangles.reshape(-1, 3)
    count = max(50, int(total / (spacing * spacing)))
    chosen = rng.choice(len(triangles), size=count, p=areas / total)
    u = rng.random((count, 1))
    v = rng.random((count, 1))
    flip = (u + v) > 1.0
    u[flip] = 1.0 - u[flip]
    v[flip] = 1.0 - v[flip]
    return triangles[chosen, 0] + u * first[chosen] + v * second[chosen]


def resolve_path(filename: str) -> Path:
    if filename.startswith("package://"):
        package, _, relative = filename[len("package://"):].partition("/")
        return Path(get_package_share_directory(package)) / relative
    if filename.startswith("file://"):
        return Path(filename[len("file://"):])
    return Path(filename).expanduser()


def load_link_meshes(urdf_path: Path, patterns, spacing: float) -> dict[str, np.ndarray]:
    """Sample the visual meshes of matching links in their link frames."""
    rng = np.random.default_rng(0)
    compiled = [re.compile(pattern) for pattern in patterns]
    meshes: dict[str, np.ndarray] = {}
    for link in ET.parse(urdf_path).getroot().findall("link"):
        name = link.get("name", "")
        if not any(pattern.search(name) for pattern in compiled):
            continue
        samples = []
        for visual in link.findall("visual"):
            mesh = visual.find("geometry/mesh")
            if mesh is None:
                continue
            path = urdf_path.parent / resolve_path(mesh.get("filename", ""))
            triangles = _read_stl(path)
            if not len(triangles) or not np.isfinite(triangles).all():
                raise ValueError(f"Expected a non-empty STL mesh with finite vertices: {path}")
            scale = np.array([float(v) for v in mesh.get("scale", "1 1 1").split()])
            if scale.shape != (3,) or not np.isfinite(scale).all():
                raise ValueError(f"Invalid mesh scale on link {name}")
            points = _sample_surface(triangles * scale, spacing, rng)
            origin = visual.find("origin")
            xyz = np.array([float(v) for v in (
                origin.get("xyz", "0 0 0") if origin is not None else "0 0 0"
            ).split()])
            rpy = [float(v) for v in (
                origin.get("rpy", "0 0 0") if origin is not None else "0 0 0"
            ).split()]
            if xyz.shape != (3,) or len(rpy) != 3 or not np.isfinite([xyz, rpy]).all():
                raise ValueError(f"Invalid visual origin on link {name}")
            rotation = Rotation.from_euler("xyz", rpy).as_matrix()
            samples.append(points @ rotation.T + xyz)
        if samples:
            meshes[name] = np.vstack(samples)
    return meshes


def voxel_downsample(points: np.ndarray, voxel: float) -> np.ndarray:
    """Keep the first input point per occupied voxel, without averaging XYZ."""
    keys = np.floor(points / voxel).astype(np.int64)
    _, index = np.unique(keys, axis=0, return_index=True)
    return points[np.sort(index)]


# ----------------------------------------------------------------------
# Fitting


class Fitter:
    """Bounded robust ICP of camera points onto the robot mesh in the parent frame.

    ``datasets`` holds one (mesh points, camera points) pair per arm pose; mesh
    points are in the parent frame and camera points remain camera-local.  All poses
    share the single camera transform being estimated.  ``planes`` holds
    optional (camera-local floor points, parent-frame plane point and normal)
    triples.  Nearby arm geometry can weakly constrain rotation and translation
    separately; a distant floor reference adds tilt and height constraints.
    """

    def __init__(
        self,
        datasets,
        initial: np.ndarray,
        max_translation: float,
        max_rotation: float,
        planes=(),
        plane_weight: float = 1.0,
    ) -> None:
        self.datasets = [(cKDTree(model), points) for model, points in datasets]
        self.planes = list(planes)
        self.plane_weight = plane_weight
        self.initial = initial
        self.max_translation = max_translation
        self.max_rotation = max_rotation

    def heights(self, params: np.ndarray) -> list[np.ndarray]:
        matrix = self.matrix(params)
        return [
            (apply_transform(matrix, points) - center) @ normal
            for points, center, normal in self.planes
        ]

    def floor_report(self, params: np.ndarray, gate: float = 0.03) -> str:
        if not self.planes:
            return "floor: not used"
        matrix = self.matrix(params)
        inliers, offsets, tilts = 0, [], []
        for points, center, normal in self.planes:
            world = apply_transform(matrix, points)
            height = (world - center) @ normal
            near = np.abs(height) < gate
            inliers += int(near.sum())
            if near.sum() >= 50:
                offsets.append(np.median(height[near]))
                fitted = world[near] - world[near].mean(axis=0)
                fitted_normal = np.linalg.svd(fitted, full_matrices=False)[2][-1]
                tilts.append(math.degrees(math.acos(min(1.0, abs(fitted_normal @ normal)))))
        total = sum(len(points) for points, _, _ in self.planes)
        if not offsets:
            return f"floor: {inliers}/{total} points within {gate * 100:.0f} cm"
        return (
            f"floor: {inliers}/{total} points within {gate * 100:.0f} cm, height "
            f"{np.mean(offsets) * 1000:+.1f} mm, tilt {np.mean(tilts):.2f} deg"
        )

    @property
    def point_count(self) -> int:
        return sum(len(points) for _, points in self.datasets)

    def matrix(self, params: np.ndarray) -> np.ndarray:
        """Camera pose = rotation delta about its origin, then translation delta."""
        rotation = Rotation.from_rotvec(params[:3]).as_matrix() @ self.initial[:3, :3]
        return _matrix(rotation, self.initial[:3, 3] + params[3:])

    def distances(self, params: np.ndarray) -> list[np.ndarray]:
        matrix = self.matrix(params)
        return [tree.query(apply_transform(matrix, points))[0] for tree, points in self.datasets]

    def score(self, params: np.ndarray, gate: float, index: int | None = None):
        per_pose = self.distances(params)
        if index is not None:
            per_pose = [per_pose[index]]
        distances = np.concatenate(per_pose)
        inliers = distances < gate
        rms = float(np.sqrt(np.mean(distances[inliers] ** 2))) if inliers.any() else math.inf
        return int(inliers.sum()), rms

    def _within_bounds(self, params: np.ndarray) -> np.ndarray:
        rotation = params[:3]
        angle = np.linalg.norm(rotation)
        if angle > self.max_rotation:
            rotation = rotation * (self.max_rotation / angle)
        translation = params[3:]
        distance = np.linalg.norm(translation)
        if distance > self.max_translation:
            translation = translation * (self.max_translation / distance)
        return np.concatenate([rotation, translation])

    def refine(self, params: np.ndarray, gates, iterations: int = 6) -> np.ndarray:
        bound = np.array([self.max_rotation] * 3 + [self.max_translation] * 3)
        for gate in gates:
            for _ in range(iterations):
                matrix = self.matrix(params)
                sources, targets = [], []
                for tree, points in self.datasets:
                    distances, index = tree.query(apply_transform(matrix, points))
                    inliers = distances < gate
                    sources.append(points[inliers])
                    targets.append(tree.data[index[inliers]])
                source = np.vstack(sources)
                target = np.vstack(targets)
                if len(source) < 30:
                    break
                plane_gate = max(2.0 * gate, 0.03)
                floor = []
                for (points, center, normal), height in zip(
                    self.planes, self.heights(params)
                ):
                    near = np.abs(height) < plane_gate
                    if near.any():
                        floor.append((points[near], center, normal))
                floor_count = sum(len(points) for points, _, _ in floor)
                # Give the floor about the same total weight as the arm points.
                weight = self.plane_weight * math.sqrt(
                    3.0 * len(source) / max(floor_count, 1)
                )

                def residual(x, source=source, target=target, floor=floor, weight=weight):
                    matrix = self.matrix(x)
                    terms = [(apply_transform(matrix, source) - target).ravel()]
                    for points, center, normal in floor:
                        height = (apply_transform(matrix, points) - center) @ normal
                        terms.append(weight * height)
                    return np.concatenate(terms)

                result = least_squares(
                    residual, params, bounds=(-bound, bound),
                    loss="huber", f_scale=0.5 * gate, max_nfev=50,
                )
                step = np.linalg.norm(result.x - params)
                params = self._within_bounds(result.x)
                if step < 1.0e-5:
                    break
        return params

    def combined_score(self, params: np.ndarray, gate: float = 0.01) -> float:
        """Arm inlier fraction plus floor inlier fraction (each in [0, 1])."""
        arm = np.concatenate(self.distances(params))
        value = float(np.mean(arm < gate))
        if self.planes:
            floor = np.abs(np.concatenate(self.heights(params)))
            value += float(np.mean(floor < 1.5 * gate))
        return value

    def search(self, coarse_step: float, coarse_gate: float, gates, seeds: int = 6):
        """Coarse grid over translation and rotation seeds, then refine the best."""
        # Keep the coarse grid about 9 steps across for larger search spheres.
        coarse_step = max(coarse_step, self.max_translation / 4.0)
        offsets = np.arange(-self.max_translation, self.max_translation + 1e-9, coarse_step)
        translations = [
            np.array([x, y, z])
            for x in offsets for y in offsets for z in offsets
            if x * x + y * y + z * z <= self.max_translation ** 2 + 1e-12
        ]
        if not translations:
            translations = [np.zeros(3)]
        # Rotation seeds about each torso axis: +-5 deg, plus +-half the limit
        # when a wider rotation range is allowed (e.g. after moving the camera).
        angles = sorted({min(math.radians(5.0), self.max_rotation)} | (
            {0.5 * self.max_rotation} if 0.5 * self.max_rotation > math.radians(5.0)
            else set()
        ))
        rotations = [np.zeros(3)] + [
            sign * angle * axis
            for angle in angles for axis in np.eye(3) for sign in (1.0, -1.0)
        ]
        # Score the coarse grid on a subsample for speed.
        rng = np.random.default_rng(0)
        full = (self.datasets, self.planes)
        self.datasets = [
            (tree, points[rng.choice(len(points), min(len(points), 600), replace=False)])
            for tree, points in self.datasets
        ]
        self.planes = [
            (points[rng.choice(len(points), min(len(points), 300), replace=False)], c, n)
            for points, c, n in self.planes
        ]
        candidates = [np.concatenate([r, t]) for r in rotations for t in translations]
        coarse = [self.combined_score(p, coarse_gate) for p in candidates]
        self.datasets, self.planes = full
        order = np.argsort(coarse)[::-1]
        starts = [np.zeros(6)] + [candidates[i] for i in order[:seeds]]
        # Also refine the best translation of every rotation seed: the arm-only
        # score has a long rotation/translation valley, so the global top few
        # can all sit in the wrong part of it.
        per_rotation = len(translations)
        for index in range(len(rotations)):
            block = coarse[index * per_rotation:(index + 1) * per_rotation]
            starts.append(candidates[index * per_rotation + int(np.argmax(block))])
        best = None
        for start in starts:
            params = self.refine(start, gates)
            value = self.combined_score(params, gates[-1])
            if best is None or value > best[1]:
                best = (params, value)
        return best
