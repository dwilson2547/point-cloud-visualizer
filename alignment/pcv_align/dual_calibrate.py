"""Dual-lidar extrinsic calibration from two same-walk raw-capture sessions.

Estimates X_AB (pose of sensor B in sensor A's frame) from the two sessions' batch
logs — see docs/dual-vlp16-head.md. Two independent estimators:

1. **Map + reference poses.** Build a world-frame map per session (batch poses from
   the server-side odometry), register map B into map A with ICP seeded with the CAD
   nominal; the result M (world_A <- world_B) composed with near-simultaneous
   reference poses gives X_BA = T_B(t*)^-1 · M^-1 · T_A(t*), constant across t*.
   The spread across reference times is itself a quality metric.

2. **Hand-eye (conjugacy).** The rig is rigid, so per-time poses satisfy
   T_A(t) = M · T_B(t) · X_BA, and relative motions are conjugate:
   D_A = X_BA^-1 · D_B · X_BA. Rotation axes give R by orthogonal Procrustes
   (exact in the noise-free case; needs axis diversity — report conditioning),
   then translation follows linearly per motion pair.

The two agree to well under a degree / a few mm on a good capture. The seed needs
neither estimator to be exact — only inside the ICP convergence basin.
"""
from __future__ import annotations

import argparse
from dataclasses import dataclass
from datetime import datetime, timezone
import json
import sys

import numpy as np

from .log import Batch, parse_log, pose_to_matrix

# CAD nominal for the dual head (docs/dual-vlp16-head.md): exactly 90 deg about the
# tilt axis; t = (-(59.25+h), 0, -(59.25+h)) mm with h = 37.7 mm base->origin.
NOMINAL_R_AB = np.array([[0.0, 0.0, -1.0], [0.0, 1.0, 0.0], [1.0, 0.0, 0.0]])
NOMINAL_T_AB = np.array([-99.975, 0.0, -99.975]) / 1000.0  # |t| = 141.351 mm


@dataclass
class CalibrationResult:
    x_ab: np.ndarray  # 4x4, pose of B in A's frame
    map_fitness: float
    map_rmse: float
    ref_spread_deg: float
    ref_spread_m: float
    handeye_x_ab: np.ndarray | None
    handeye_axis_ratio: float
    seed_offset_deg: float = 0.0  # A's pose at B's session start (0 = static rig)
    seed_offset_m: float = 0.0

    def summary(self) -> str:
        lines = []
        rot_deg = np.rad2deg(rotation_delta(self.x_ab[:3, :3], NOMINAL_R_AB))
        t_delta = self.x_ab[:3, 3] - NOMINAL_T_AB
        lines.append(f"X_AB rotation: {np.rad2deg(rotation_angle(self.x_ab[:3, :3])):.2f} deg total | "
                     f"{rot_deg:.3f} deg from nominal")
        t_mm = np.round(self.x_ab[:3, 3] * 1000, 2)
        lines.append(f"X_AB translation: [{t_mm[0]:.2f}, {t_mm[1]:.2f}, {t_mm[2]:.2f}] mm | "
                     f"|t| = {np.linalg.norm(self.x_ab[:3, 3]) * 1000:.2f} mm "
                     f"(nominal 141.35) | delta from nominal {np.linalg.norm(t_delta) * 1000:.2f} mm")
        lines.append(f"map ICP: fitness {self.map_fitness:.3f}, inlier rmse {self.map_rmse * 1000:.1f} mm")
        lines.append(f"reference-pose stability: {self.ref_spread_deg:.3f} deg / {self.ref_spread_m * 1000:.1f} mm spread")
        lines.append(f"seed assumption (A at B's start): {self.seed_offset_deg:.1f} deg / "
                     f"{self.seed_offset_m * 100:.0f} cm from identity — "
                     + ("valid" if self.seed_offset_deg < 10 and self.seed_offset_m < 0.5
                        else "RIG MOVED BETWEEN SESSION STARTS, ICP seed unreliable"))
        if self.handeye_x_ab is not None:
            he = self.handeye_x_ab
            lines.append(f"hand-eye X_AB: agrees with map-based within "
                         f"{np.rad2deg(rotation_delta(he[:3, :3], self.x_ab[:3, :3])):.3f} deg / "
                         f"{np.linalg.norm(he[:3, 3] - self.x_ab[:3, 3]) * 1000:.1f} mm "
                         f"(axis conditioning {self.handeye_axis_ratio:.2f})")
        else:
            lines.append(f"hand-eye: insufficient axis diversity (ratio {self.handeye_axis_ratio:.2f}) — map-based only")
        return "\n".join(lines)


def rotation_angle(r: np.ndarray) -> float:
    return np.arccos(np.clip((np.trace(r) - 1.0) / 2.0, -1.0, 1.0))


def rotation_delta(r_a: np.ndarray, r_b: np.ndarray) -> float:
    return rotation_angle(r_a @ r_b.T)


def inv(m: np.ndarray) -> np.ndarray:
    out = np.eye(4)
    out[:3, :3] = m[:3, :3].T
    out[:3, 3] = -m[:3, :3].T @ m[:3, 3]
    return out


def se3(r: np.ndarray | None = None, t: np.ndarray | None = None) -> np.ndarray:
    m = np.eye(4)
    if r is not None:
        m[:3, :3] = r
    if t is not None:
        m[:3, 3] = t
    return m


def log_rotation(r: np.ndarray) -> np.ndarray:
    """Rotation-vector (axis * angle) of a rotation matrix."""
    angle = rotation_angle(r)
    if angle < 1e-9:
        return np.zeros(3)
    axis = np.array([r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1]])
    return axis / (2.0 * np.sin(angle)) * angle


def batch_matrix(batch: Batch) -> np.ndarray:
    return np.asarray(batch.pose, dtype=np.float64)


def parse_timestamp(ts: str) -> float:
    return datetime.fromisoformat(ts.replace("Z", "+00:00")).timestamp()


def load_session(path: str) -> list[tuple[float, np.ndarray, np.ndarray]]:
    """(wall time, world_T_sensor, sensor-frame points) per batch."""
    out = []
    for batch in parse_log(open(path, "rb").read()):
        t = parse_timestamp(batch.timestamp) if batch.timestamp else float(batch.sequence)
        out.append((t, batch_matrix(batch), batch.points))
    return out


def build_map(session, *, stride: int = 1, voxel: float = 0.05,
              min_range: float = 0.4, max_range: float = 20.0) -> np.ndarray:
    """World-frame voxel-downsampled map from a session."""
    chunks = []
    for k, (_, pose, points) in enumerate(session):
        if k % stride:
            continue
        pts = points[np.linalg.norm(points, axis=1) ** 2 > 0.0]  # degenerate zero points
        d2 = np.einsum("ij,ij->i", pts, pts)
        pts = pts[(d2 > min_range * min_range) & (d2 < max_range * max_range)]
        world = pts @ pose[:3, :3].T + pose[:3, 3]
        chunks.append(world)
    world = np.concatenate(chunks)
    keys = np.floor(world / voxel).astype(np.int64)
    _, idx = np.unique(keys, axis=0, return_index=True)
    return world[idx]


def icp_align(map_a: np.ndarray, map_b: np.ndarray, seed: np.ndarray,
              coarse: float = 0.3, fine: float = 0.06) -> tuple[np.ndarray, float, float]:
    """Refine seed (world_A <- world_B) by point-to-plane ICP of map B into map A."""
    import open3d as o3d

    def cloud(points):
        pc = o3d.geometry.PointCloud()
        pc.points = o3d.utility.Vector3dVector(points)
        return pc

    target = cloud(map_a)
    source = cloud(map_b)
    target.estimate_normals(o3d.geometry.KDTreeSearchParamHybrid(radius=0.3, max_nn=30))
    result = None
    for dist in (coarse, fine):
        result = o3d.pipelines.registration.registration_icp(
            source, target, dist, seed if result is None else result.transformation,
            o3d.pipelines.registration.TransformationEstimationPointToPlane(),
            o3d.pipelines.registration.ICPConvergenceCriteria(max_iteration=100),
        )
        assert result is not None
    return np.asarray(result.transformation), result.fitness, result.inlier_rmse


def pair_sessions(session_a, session_b) -> list[tuple[int, int, float]]:
    """Nearest-timestamp (index_a, index_b, dt) pairs."""
    ta = np.array([s[0] for s in session_a])
    tb = np.array([s[0] for s in session_b])
    pairs = []
    for j, t in enumerate(tb):
        i = int(np.argmin(np.abs(ta - t)))
        pairs.append((i, j, abs(ta[i] - t)))
    return pairs


def x_from_reference(m: np.ndarray, session_a, session_b, pairs) -> np.ndarray:
    """X_BA = T_B(t*)^-1 · M^-1 · T_A(t*) evaluated over all pairs; returns (N, 4, 4)."""
    xs = []
    for i, j, _ in pairs:
        t_a = session_a[i][1]
        t_b = session_b[j][1]
        xs.append(inv(t_b) @ inv(m) @ t_a)
    return np.asarray(xs)


def hand_eye(session_a, session_b, pairs, *,
             min_rotation_deg: float = 5.0, gap: int = 10) -> tuple[np.ndarray, float] | None:
    """X_AB from conjugate relative motions: D_A = X · D_B · X^-1.

    Motions are accumulated over `gap` consecutive pairs (~1 s at 10 Hz) so slow
    walks still produce rotations past the threshold. Rotation: log-maps conjugate
    as vectors, w_A = R_X w_B, solved by Procrustes (H = wa^T wb -> R = U V^T
    minimises ||R w_B - w_A||). Translation: from (R R_b R^T - I) t = R t_b - t_a
    per motion, least squares. Returns (X_AB, axis_conditioning) or None if the
    motions lack axis diversity.
    """
    motion = []
    for k in range(len(pairs) - gap):
        i0, j0, _ = pairs[k]
        i1, j1, _ = pairs[k + gap]
        if i1 > i0 and j1 > j0:
            d_a = inv(session_a[i0][1]) @ session_a[i1][1]
            d_b = inv(session_b[j0][1]) @ session_b[j1][1]
            if np.rad2deg(rotation_angle(d_a[:3, :3])) >= min_rotation_deg:
                motion.append((d_a, d_b))
    if len(motion) < 3:
        return None

    wa = np.array([log_rotation(d[0][:3, :3]) for d in motion])  # w_A = R_X w_B
    wb = np.array([log_rotation(d[1][:3, :3]) for d in motion])
    norms = np.linalg.norm(np.vstack([wa, wb]), axis=0)
    if norms.min() / norms.max() < 0.05:
        return None
    u, s, vt = np.linalg.svd(wa.T @ wb)
    r_x = u @ vt
    if np.linalg.det(r_x) < 0:
        u[:, -1] *= -1
        r_x = u @ vt

    rows, rhs = [], []
    for d_a, d_b in motion:
        rb, tb_ = d_b[:3, :3], d_b[:3, 3]
        ta_ = d_a[:3, 3]
        rows.append(r_x @ rb @ r_x.T - np.eye(3))
        rhs.append(r_x @ tb_ - ta_)
    t_x, *_ = np.linalg.lstsq(np.vstack(rows), np.concatenate(rhs), rcond=None)
    x_ab = se3(r_x, t_x)
    conditioning = s[1] / s[0] if s[0] > 0 else 0.0
    return x_ab, conditioning


def active_pairs(session_a, session_b, pairs, *, window: int = 10,
                 min_speed: float = 0.05) -> list[tuple[int, int, float]]:
    """Pairs where both sensors are translating: over `window` batches (~1 s),
    both sessions have moved at least min_speed m/s. Stationary bench periods
    and one-sided garbage (a scan matcher that diverged while the rig was
    being carried, measured on the first room calibration) must not
    contribute to the maps or the reference poses."""
    keep = []
    for i, j, _ in pairs:
        ia, ib = max(0, i - window), min(len(session_a) - 1, i + window)
        ja, jb = max(0, j - window), min(len(session_b) - 1, j + window)
        speed_a = np.linalg.norm(session_a[ib][1][:3, 3] - session_a[ia][1][:3, 3]) / (window / 10.0)
        speed_b = np.linalg.norm(session_b[jb][1][:3, 3] - session_b[ja][1][:3, 3]) / (window / 10.0)
        if speed_a >= min_speed and speed_b >= min_speed:
            keep.append((i, j, 0.0))
    return keep


def calibrate(session_a, session_b, *, stride: int = 2, voxel: float = 0.05,
              seed: np.ndarray | None = None) -> CalibrationResult:
    if seed is None:
        seed = se3(NOMINAL_R_AB, NOMINAL_T_AB)
    pairs = active_pairs(session_a, session_b, pair_sessions(session_a, session_b))
    if not pairs:
        raise SystemExit("no paired-motion window found — the walk never overlaps both sessions")

    # maps from the active window only (deduplicated indices, strided)
    ia = sorted({i for i, _, _ in pairs})
    ib = sorted({j for _, j, _ in pairs})
    sub_a = [session_a[i] for i in ia]
    sub_b = [session_b[j] for j in ib]
    # pair indices into the sub-sessions
    pos_a = {v: k for k, v in enumerate(ia)}
    pos_b = {v: k for k, v in enumerate(ib)}
    sub_pairs = [(pos_a[i], pos_b[j], 0.0) for i, j, _ in pairs]

    map_a = build_map(sub_a, stride=stride, voxel=voxel)
    map_b = build_map(sub_b, stride=stride, voxel=voxel)
    m, fitness, rmse = icp_align(map_a, map_b, seed)

    # reference pairs, spread over the active window
    mid = len(sub_pairs) // 6
    ref = sub_pairs[mid: 5 * len(sub_pairs) // 6]
    xs = x_from_reference(m, sub_a, sub_b, ref)
    r_angles = [np.rad2deg(rotation_delta(x[:3, :3], xs[0][:3, :3])) for x in xs]
    t_deltas = [np.linalg.norm(x[:3, 3] - xs[0][:3, 3]) for x in xs]

    he = hand_eye(session_a, session_b, pairs)
    he_x, cond = (he if he else (None, 0.0))

    # seed-assumption check: the ICP seed presumes the rig was static between the
    # two session starts, i.e. A's odometry pose at B's first batch is ~identity
    b_start = min(range(len(session_a)),
                  key=lambda k: abs(session_a[k][0] - session_b[0][0]))
    t0 = session_a[b_start][1]
    seed_deg = np.rad2deg(rotation_angle(t0[:3, :3]))
    seed_m = float(np.linalg.norm(t0[:3, 3]))

    return CalibrationResult(
        x_ab=inv(np.median(xs, axis=0)),
        map_fitness=float(fitness),
        map_rmse=float(rmse),
        ref_spread_deg=float(max(r_angles[1:])),
        ref_spread_m=float(max(t_deltas[1:])),
        handeye_x_ab=he_x,
        handeye_axis_ratio=float(cond),
        seed_offset_deg=float(seed_deg),
        seed_offset_m=seed_m,
    )


def synthetic_self_test() -> None:
    """Recover a known X_AB from a synthetic dual-sensor walk through the box room.

    Mirrors the real raw-capture situation: each session's odometry starts at
    identity (its own KISS-ICP world frame), so the map alignment M equals X_AB.
    """
    from .synthetic import Scenario, rectangle_path, scan_room

    rng = np.random.default_rng(11)
    sc = Scenario(noise_m=0.005, step_m=0.15)
    rig_poses = rectangle_path(sc)

    # tilt the rig while it walks: yaw-only motion leaves the hand-eye
    # rotation unobservable (axis-conditioning check), so give the walk real
    # pitch/roll swings on a rotating axis
    for k, pose in enumerate(rig_poses):
        axis = np.array([np.cos(k / 5.0), np.sin(k / 5.0), 0.3])
        tilt = _axis_angle(axis, np.deg2rad(8.0 * np.sin(k / 3.5)))
        pose = pose @ se3(tilt)
        rig_poses[k] = pose

    # true X_AB: nominal rotated a little and shifted; what the estimator must find
    true_x_ab = se3(NOMINAL_R_AB @ _axis_angle([0.1, -0.05, 0.2], np.deg2rad(1.7)),
                    NOMINAL_T_AB + np.array([0.004, -0.002, 0.006]))

    world_a, world_b = [], []
    for k, rig in enumerate(rig_poses):
        world_a.append(rig)                 # world_T_A
        world_b.append(rig @ true_x_ab)     # world_T_B

    # rebase each to its own first-pose frame, exactly as KISS-ICP worlds start
    a0, b0 = inv(world_a[0]), inv(world_b[0])
    session_a, session_b = [], []
    for k, (wa, wb) in enumerate(zip(world_a, world_b)):
        t = 1700000000.0 + k * 0.1
        ta, tb = a0 @ wa, b0 @ wb
        # scan_room ray-casts against the room in world coordinates, so it must
        # see the world poses; the rebased poses ride along for the map building.
        session_a.append((t, ta, scan_room(wa, sc, rng)))
        session_b.append((t, tb, scan_room(wb, sc, rng)))

    result = calibrate(session_a, session_b, stride=1, voxel=0.05,
                       seed=se3(NOMINAL_R_AB, NOMINAL_T_AB))
    print("[self-test] recovered X_AB vs truth:")
    print(f"  rotation error {np.rad2deg(rotation_delta(result.x_ab[:3, :3], true_x_ab[:3, :3])):.4f} deg")
    print(f"  translation error {np.linalg.norm(result.x_ab[:3, 3] - true_x_ab[:3, 3]) * 1000:.2f} mm")
    if result.handeye_x_ab is not None:
        print(f"  hand-eye rotation error "
              f"{np.rad2deg(rotation_delta(result.handeye_x_ab[:3, :3], true_x_ab[:3, :3])):.4f} deg")
        print(f"  hand-eye translation error "
              f"{np.linalg.norm(result.handeye_x_ab[:3, 3] - true_x_ab[:3, 3]) * 1000:.2f} mm")
    assert np.rad2deg(rotation_delta(result.x_ab[:3, :3], true_x_ab[:3, :3])) < 0.5, "rotation recovery failed"
    assert np.linalg.norm(result.x_ab[:3, 3] - true_x_ab[:3, 3]) < 0.02, "translation recovery failed"


def _axis_angle(axis: np.ndarray, angle: float) -> np.ndarray:
    """Rodrigues: unit-axis skew form, R = I + sin(a) K + (1 - cos(a)) K^2."""
    axis = axis / np.linalg.norm(axis)
    k = np.array([[0.0, -axis[2], axis[1]], [axis[2], 0.0, -axis[0]], [-axis[1], axis[0], 0.0]])
    return np.eye(3) + np.sin(angle) * k + (1.0 - np.cos(angle)) * (k @ k)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--session-a", help="session id of sensor A (fetches the log)")
    parser.add_argument("--session-b", help="session id of sensor B")
    parser.add_argument("--log-a", help="batch log file for A (overrides --session-a)")
    parser.add_argument("--log-b", help="batch log file for B")
    parser.add_argument("--server-url", default="http://localhost:8080")
    parser.add_argument("--stride", type=int, default=2)
    parser.add_argument("--voxel", type=float, default=0.05)
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--json-out", help="write the result summary as JSON here")
    args = parser.parse_args(argv)

    if args.self_test:
        synthetic_self_test()
        return 0

    def path_for(log_flag, session_flag):
        if log_flag:
            return log_flag
        from .cli import fetch_log
        import tempfile, os
        fd, tmp = tempfile.mkstemp(suffix=".log")
        os.close(fd)
        fetch_log(args.server_url, session_flag, tmp)
        return tmp

    session_a = load_session(path_for(args.log_a, args.session_a))
    session_b = load_session(path_for(args.log_b, args.session_b))
    print(f"session A: {len(session_a)} batches | session B: {len(session_b)} batches", file=sys.stderr)
    result = calibrate(session_a, session_b, stride=args.stride, voxel=args.voxel)
    print(result.summary())
    if args.json_out:
        npose = {"translation_m": result.x_ab[:3, 3].tolist(),
                 "rotation": result.x_ab[:3, :3].tolist()}
        with open(args.json_out, "w") as f:
            json.dump({"x_ab": npose,
                       "map_fitness": result.map_fitness,
                       "map_rmse_m": result.map_rmse,
                       "handeye": None if result.handeye_x_ab is None else {
                           "translation_m": result.handeye_x_ab[:3, 3].tolist(),
                           "rotation": result.handeye_x_ab[:3, :3].tolist()}}, f, indent=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
