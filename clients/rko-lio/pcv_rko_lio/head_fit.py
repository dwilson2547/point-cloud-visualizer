"""How lidar B is turned on the head, from walls both lidars see (scripts/fit-head.ts makes the input).

Input: float32 (pairs, 2, 16, bins, 3), NaN where a laser saw nothing: for every pair of spins both
clouds, each in its own lidar's axes and corrected for motion to the same moment, by laser in order
of elevation and by direction. Needs no odometry and no map.

Flat patches of one lidar are held against flat patches of the other that face the same way, over all
pairs at once. Fitted: the rotation, and B's place along x, the hinge. **B's place along y and z is
not fitted but taken from the start** (CAD): the two lidars share the walls ahead and behind, and
hardly any floor, ceiling or side wall, so a walk does not show it. Fitted anyway, it slid by 50 mm
from the first quarter of walk-2026-12-20-221715 to the last.
"""

from __future__ import annotations

import argparse
import json

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

SIDE = 3  # directions to either side that span a patch
FLAT_M = 0.012  # how far a patch's middle may be off the line between its sides
SAME_WAY = 0.96  # cosine between the two patches' normals
CAD = Rotation.from_euler("x", -90, degrees=True).as_matrix()
REACH_M = (0.3, 0.2, 0.12, 0.08, 0.06, 0.05, 0.05, 0.05, 0.05, 0.05)  # one step each


def patches(grid: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Middles and normals of the flat patches in one cloud (16, bins, 3)."""
    middle = grid[1:-1]
    left, right = np.roll(grid, SIDE, axis=1)[1:-1], np.roll(grid, -SIDE, axis=1)[1:-1]
    below, above = grid[:-2], grid[2:]
    across, up = right - left, above - below
    normal = np.cross(across, up)
    size = np.linalg.norm(normal, axis=-1)
    with np.errstate(invalid="ignore", divide="ignore"):
        normal = normal / size[..., None]
        flat = (np.abs(((left + right) / 2 - middle) * normal).sum(-1) < FLAT_M) & (
            np.abs((((above + below) / 2 - middle) * normal).sum(-1)) < FLAT_M
        )
        # Neither a sliver nor a patch across a doorway, nor one seen edge on.
        lengths = np.linalg.norm(across, axis=-1), np.linalg.norm(up, axis=-1)
        good = flat & (lengths[0] < 0.6) & (lengths[1] < 1.2) & (size > 0.5 * lengths[0] * lengths[1])
        good &= np.abs((middle * normal).sum(-1)) > 0.3 * np.linalg.norm(middle, axis=-1)
    return middle[good], normal[good]


def facing_lidar(middles: np.ndarray, normals: np.ndarray) -> np.ndarray:
    return normals * -np.sign((middles * normals).sum(1))[:, None]


def flat_clouds(grids: np.ndarray) -> list[tuple]:
    clouds = []
    for a, b in grids:
        (pa, na), (pb, nb) = patches(a), patches(b)
        if len(pa) >= 100 and len(pb) >= 100:
            clouds.append((pa, facing_lidar(pa, na), cKDTree(pa), pb, facing_lidar(pb, nb)))
    return clouds


def fit(clouds: list[tuple], start: tuple[np.ndarray, np.ndarray]) -> dict:
    """p_A = R p_B + t."""
    if len(clouds) < 5:
        raise ValueError(f"only {len(clouds)} pairs of spins with flat surfaces in both")
    r, t = np.array(start[0], dtype=float), np.array(start[1], dtype=float)
    for reach in REACH_M:
        at, normals, errors = [], [], []
        for pa, na, tree, pb, nb in clouds:
            moved = pb @ r.T + t
            d, i = tree.query(moved, distance_upper_bound=max(reach, 0.1))
            ok = np.flatnonzero(np.isfinite(d))
            ok = ok[((nb[ok] @ r.T) * na[i[ok]]).sum(1) > SAME_WAY]
            at.append(moved[ok])
            normals.append(na[i[ok]])
            errors.append(((pa[i[ok]] - moved[ok]) * na[i[ok]]).sum(1))
        p, n, e = np.concatenate(at), np.concatenate(normals), np.concatenate(errors)
        near = np.abs(e) < reach
        p, n, e = p[near], n[near], e[near]
        if len(e) < 200:
            raise ValueError("the lidars share too few flat surfaces")
        scale = max(1.48 * float(np.median(np.abs(e))), 1e-4)
        w = 1 / (1 + (e / scale) ** 2)
        # Walls ahead outnumber everything else by ten to one and would drown it.
        kind = (np.abs(n) > 0.7) @ [1, 2, 4]
        w = w / np.maximum(np.bincount(kind, minlength=8)[kind], len(e) / 20)
        j = np.hstack([np.cross(p, n), n[:, :1]])
        step = np.linalg.solve((j * w[:, None]).T @ j, (j * w[:, None]).T @ e)
        r = Rotation.from_rotvec(step[:3]).as_matrix() @ r
        t = t + [step[3], 0, 0]
    return {
        "rotation_xyzw": Rotation.from_matrix(r).as_quat().tolist(),
        "translation_m": t.tolist(),
        "residual_mm": 1000 * scale,
        "pairs": len(clouds),
        "off_cad_deg": np.degrees(Rotation.from_matrix(r @ CAD.T).as_rotvec()).tolist(),
    }


def fit_with_quarters(grids: np.ndarray, start: tuple[np.ndarray, np.ndarray]) -> dict:
    clouds = flat_clouds(grids)
    whole = fit(clouds, start)
    quarters = []
    for k in range(4):
        try:
            quarters.append(fit(clouds[k * len(clouds) // 4 : (k + 1) * len(clouds) // 4], start)["off_cad_deg"])
        except ValueError:
            pass  # too little in that part; the caller sees how many there are
    return {**whole, "quarters_off_cad_deg": quarters}


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("grids")
    parser.add_argument("--bins", type=int, required=True)
    parser.add_argument("--start", required=True, help="JSON with rotation_xyzw and translation_m")
    args = parser.parse_args()
    grids = np.fromfile(args.grids, dtype="<f4").reshape(-1, 2, 16, args.bins, 3).astype(np.float64)
    start = json.loads(args.start)
    rotation = Rotation.from_quat(start["rotation_xyzw"]).as_matrix()
    print(json.dumps(fit_with_quarters(grids, (rotation, start["translation_m"]))))


if __name__ == "__main__":
    main()
