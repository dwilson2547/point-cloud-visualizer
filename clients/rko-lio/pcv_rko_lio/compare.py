"""Scores maps made from the same walk by different odometry, from their batch logs:

    python -m pcv_rko_lio.compare --data-dir ~/pcv-live/8080 <walk>-joined-4 <walk>-rko

- return error: how far the odometry's idea of "end seen from start" is from the real one. The real
  one comes from matching the last spins straight onto the first, without anything in between. The
  rig has to be parked for those 2 s at both ends, in view of the same walls: the spins are stacked as
  they are, because the odometry's own poses wander by up to 10 cm even then, and would move the
  "real" end with them. With no good match it is left out.
- wander at rest: how far the poses of those parked spins lie apart, the worse of the two ends.
- cells: 5 cm cells filled per 1,000 points. Walls drawn twice or blurred fill more.
- wall: how thick flat surfaces are (median over 25 cm cubes, one standard deviation).
- path: 1 s averages, so that jitter between spins does not count as distance. Jitter is how far
  a spin lies from the middle of its neighbours (median).

Compare maps with the same points in them only: the same --min-range, and the operator removed from
both or neither. The last three numbers all change with what is in the map.
"""

from __future__ import annotations

import argparse
from dataclasses import asdict, dataclass, field
import json
from pathlib import Path
import struct
from typing import Iterable, Iterator

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

LOG_MAGIC = 0x4C564350
Q4_METERS = 0.004
CELL_M = 0.05
CUBE_M = 0.25
CUBE_MINIMUM = 200  # points
REDUCE_EVERY = 200  # spins

Spin = tuple[np.ndarray, np.ndarray]  # pose (4x4), points (n, 3) in the sensor's axes


def read_log(path: Path) -> Iterator[Spin]:
    """Every batch of a session as it was published (docs/batch-log.md)."""
    with path.open("rb") as file:
        while len(head := file.read(16)) == 16:
            magic, header_bytes, payload_bytes, _ = struct.unpack("<IIII", head)
            if magic != LOG_MAGIC:
                raise ValueError(f"{path}: damaged at byte {file.tell() - 16}")
            head, payload = file.read(header_bytes), file.read(payload_bytes)
            if len(head) < header_bytes or len(payload) < payload_bytes:
                return  # the last record was cut off
            header = json.loads(head)
            if header.get("point_format") == "xyzi_q4_v2":
                raw = np.frombuffer(payload, dtype=np.dtype([("xyz", "<i2", 3), ("i", "u1")]))
                points = raw["xyz"].astype(np.float64) * Q4_METERS
            else:
                raw = np.frombuffer(payload, dtype=np.dtype([("xyz", "<f4", 3), ("rest", "V6")]))
                points = raw["xyz"].astype(np.float64)
            pose = np.eye(4)
            pose[:3, :3] = Rotation.from_quat(header["pose"]["rotation_xyzw"]).as_matrix()
            pose[:3, 3] = header["pose"]["translation_m"]
            yield pose, points


def cell_keys(points: np.ndarray, size: float) -> np.ndarray:
    ijk = np.floor(points / size).astype(np.int64) + (1 << 20)
    return (ijk[:, 0] << 42) | (ijk[:, 1] << 21) | ijk[:, 2]


@dataclass
class Sharpness:
    """Cells and wall thickness, added up a few hundred spins at a time."""

    points: int = 0
    _pending: list[np.ndarray] = field(default_factory=list)
    _cells: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=np.int64))
    _cubes: np.ndarray = field(default_factory=lambda: np.empty(0, dtype=np.int64))
    _sums: np.ndarray = field(default_factory=lambda: np.empty((0, 10)))

    def add(self, world: np.ndarray) -> None:
        self.points += len(world)
        self._pending.append(world)
        if len(self._pending) >= REDUCE_EVERY:
            self._reduce()

    def _reduce(self) -> None:
        if not self._pending:
            return
        world = np.concatenate(self._pending)
        self._pending = []
        self._cells = np.union1d(self._cells, cell_keys(world, CELL_M))
        # Count, sums and products of the position inside the cube: enough for its covariance.
        x, y, z = (world / CUBE_M - np.floor(world / CUBE_M)).T * CUBE_M
        terms = [np.ones_like(x), x, y, z, x * x, x * y, x * z, y * y, y * z, z * z]
        cubes, index = np.unique(cell_keys(world, CUBE_M), return_inverse=True)
        sums = np.stack([np.bincount(index, weights=t, minlength=len(cubes)) for t in terms], axis=1)
        merged, index = np.unique(np.concatenate([self._cubes, cubes]), return_inverse=True)
        both = np.concatenate([self._sums, sums])
        self._sums = np.stack([np.bincount(index, weights=both[:, i], minlength=len(merged)) for i in range(10)], axis=1)
        self._cubes = merged

    def result(self) -> tuple[float, float]:
        """5 cm cells per 1,000 points, and the median thickness of flat cubes in metres."""
        self._reduce()
        s = self._sums[self._sums[:, 0] >= CUBE_MINIMUM]
        cells = 1000 * len(self._cells) / max(1, self.points)
        if len(s) == 0:
            return cells, float("nan")
        n = s[:, 0]
        mean = s[:, 1:4] / n[:, None]
        cov = np.empty((len(s), 3, 3))
        for column, (i, j) in enumerate([(0, 0), (0, 1), (0, 2), (1, 1), (1, 2), (2, 2)], start=4):
            cov[:, i, j] = cov[:, j, i] = s[:, column] / n - mean[:, i] * mean[:, j]
        spread = np.sqrt(np.clip(np.linalg.eigvalsh(cov), 0, None))
        # Flat: wide in two directions, and much thinner in the third.
        flat = (spread[:, 1] > 0.04) & (spread[:, 0] < 0.4 * spread[:, 1])
        return cells, float(np.median(spread[flat, 0])) if flat.any() else float("nan")


def thin(points: np.ndarray, size: float) -> np.ndarray:
    return points[np.unique(cell_keys(points, size), return_index=True)[1]]


def match(source: np.ndarray, target: np.ndarray, guess: np.ndarray) -> tuple[np.ndarray, float]:
    """Point-to-plane ICP: the pose of `source` in `target`, and the share of its points that end
    up within 5 cm of a surface there."""
    source, target = thin(source, 0.05), thin(target, 0.03)
    tree = cKDTree(target)
    near = target[tree.query(target, k=12)[1]]
    _, vectors = np.linalg.eigh(np.einsum("nki,nkj->nij", *(near - near.mean(axis=1, keepdims=True),) * 2))
    normals = vectors[:, :, 0]
    pose = guess.copy()
    for reach in [1.0] * 15 + [0.5] * 15 + [0.2] * 20 + [0.1] * 20:
        moved = source @ pose[:3, :3].T + pose[:3, 3]
        distance, index = tree.query(moved, distance_upper_bound=reach)
        ok = np.isfinite(distance)
        if ok.sum() < 100:
            return pose, 0.0
        p, q, n = moved[ok], target[index[ok]], normals[index[ok]]
        residual = np.einsum("ij,ij->i", q - p, n)
        weight = 1 / (1 + (residual / (reach / 5)) ** 2)
        jacobian = np.hstack([np.cross(p, n), n]) * weight[:, None]
        step = np.linalg.lstsq(jacobian, residual * weight, rcond=None)[0]
        change = np.eye(4)
        change[:3, :3] = Rotation.from_rotvec(step[:3]).as_matrix()
        change[:3, 3] = step[3:]
        pose = change @ pose
    moved = source @ pose[:3, :3].T + pose[:3, 3]
    return pose, float((tree.query(moved)[0] < 0.05).mean())


@dataclass
class Score:
    spins: int
    path_m: float
    jitter_mm: float
    heading_deg: float  # total turn about up, whole turns included
    end_to_start_m: float
    match_share: float  # how well the last spins fit onto the first
    true_end_to_start_m: float  # by that match
    return_error_m: float
    return_error_deg: float
    rest_wander_m: float  # only of a walk that came back: otherwise it was moving at the end
    cells_per_1000: float
    wall_mm: float


# Share of the last spins' points that must land on a wall of the first ones for the return to count.
# Two real returns gave 0.59-0.70; matches with other places in the walk 0.03-0.15, and with a place
# around the corner from the start 0.29 (2026-12-22).
GOOD_MATCH = 0.5


def mean_pose(poses: list[np.ndarray]) -> np.ndarray:
    pose = np.eye(4)
    pose[:3, :3] = Rotation.from_matrix([p[:3, :3] for p in poses]).mean().as_matrix()
    pose[:3, 3] = np.mean([p[:3, 3] for p in poses], axis=0)
    return pose


def wander(poses: list[np.ndarray]) -> float:
    at = np.array([p[:3, 3] for p in poses])
    return float(np.linalg.norm(at[:, None] - at[None], axis=2).max())


def score(spins: Iterable[Spin], parked: int = 20) -> Score:
    poses: list[np.ndarray] = []
    first: list[Spin] = []
    last: list[Spin] = []
    sharp = Sharpness()
    for pose, points in spins:
        poses.append(pose)
        sharp.add(points @ pose[:3, :3].T + pose[:3, 3])
        if len(first) < parked:
            first.append((pose, points))
        last = [*last[-(parked - 1) :], (pose, points)]
    if len(poses) < 2 * parked:
        raise ValueError(f"{len(poses)} spins; at least {2 * parked} are needed")

    begin, end = [t for t, _ in first], [t for t, _ in last]
    claimed = np.linalg.inv(mean_pose(begin)) @ mean_pose(end)
    true, share = match(np.concatenate([p for _, p in last]), np.concatenate([p for _, p in first]), claimed)
    error = np.linalg.inv(true) @ claimed
    good = share >= GOOD_MATCH
    nan = float("nan")

    track = np.array([p[:3, 3] for p in poses])
    smooth = np.array([track[i : i + 10].mean(axis=0) for i in range(0, len(track), 10)])
    headings = np.unwrap([np.arctan2(p[1, 0], p[0, 0]) for p in poses])
    cells, wall = sharp.result()
    return Score(
        spins=len(poses),
        path_m=float(np.linalg.norm(np.diff(smooth, axis=0), axis=1).sum()),
        jitter_mm=1000 * float(np.median(np.linalg.norm(track[1:-1] - (track[:-2] + track[2:]) / 2, axis=1))),
        heading_deg=float(np.degrees(headings[-1] - headings[0])),
        end_to_start_m=float(np.linalg.norm(claimed[:3, 3])),
        match_share=share,
        true_end_to_start_m=float(np.linalg.norm(true[:3, 3])) if good else nan,
        return_error_m=float(np.linalg.norm(error[:3, 3])) if good else nan,
        return_error_deg=float(np.degrees(Rotation.from_matrix(error[:3, :3]).magnitude())) if good else nan,
        rest_wander_m=max(wander(begin), wander(end)) if good else nan,
        cells_per_1000=cells,
        wall_mm=1000 * wall,
    )


ROWS = [
    ("spins", "spins", "{:.0f}"),
    ("return error", "return_error_m", "{:.3f} m"),
    ("return error, angle", "return_error_deg", "{:.2f} deg"),
    ("wander at rest", "rest_wander_m", "{:.3f} m"),
    ("end to start, by the odometry", "end_to_start_m", "{:.3f} m"),
    ("end to start, really", "true_end_to_start_m", "{:.3f} m"),
    ("last spins fitting the first", "match_share", "{:.0%}"),
    ("cells per 1,000 points", "cells_per_1000", "{:.1f}"),
    ("wall thickness", "wall_mm", "{:.1f} mm"),
    ("path", "path_m", "{:.1f} m"),
    ("jitter", "jitter_mm", "{:.1f} mm"),
    ("heading, total", "heading_deg", "{:.1f} deg"),
]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("sessions", nargs="+")
    parser.add_argument("--data-dir", type=Path, default=Path.home() / "pcv-live" / "8080")
    parser.add_argument("--json", action="store_true", help="one JSON object per session, for programs")
    args = parser.parse_args()
    scores = [score(read_log(args.data_dir / "log" / f"{name}.log")) for name in args.sessions]
    if args.json:
        for s in scores:
            print(json.dumps({name: None if v != v else v for name, v in asdict(s).items()}))
        return
    print("| | " + " | ".join(args.sessions) + " |\n|---|" + "---|" * len(scores))
    for label, name, form in ROWS:
        values = [getattr(s, name) for s in scores]
        print(f"| {label} | " + " | ".join("-" if v != v else form.format(v) for v in values) + " |")


if __name__ == "__main__":
    main()
