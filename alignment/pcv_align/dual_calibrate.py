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

# CAD nominal for the dual head: exactly 90 deg about the hinge, which is each
# sensor's x axis, so R = Rx(-90). Same values as NOMINAL_DUAL_HEAD_AB in
# src/dual-head-extrinsics.ts.
NOMINAL_R_AB = np.array([[1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, -1.0, 0.0]])
NOMINAL_T_AB = np.array([0.0, 0.09998, -0.09998])


@dataclass
class CalibrationResult:
    x_ab: np.ndarray  # 4x4, pose of B in A's frame (rigidity-gated hand-eye)
    map_fitness: float
    map_rmse: float
    ref_spread_deg: float   # M-consistency spread over clean windows
    ref_spread_m: float
    handeye_axis_ratio: float
    seed_offset_deg: float = 0.0   # A's pose at B's session start (carried into nothing now)
    seed_offset_m: float = 0.0
    map_fitness_pre: float = 0.0   # fitness under the motion-derived M before ICP
    icp_correction_deg: float = 0.0  # ICP refinement of M: agreement check
    icp_correction_mm: float = 0.0
    clean_windows: int = 0
    total_windows: int = 0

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
        lines.append(f"rigid windows: {self.clean_windows}/{self.total_windows} | "
                     f"axis conditioning {self.handeye_axis_ratio:.2f}")
        lines.append(f"M-consistency over clean windows: {self.ref_spread_deg:.3f} deg / "
                     f"{self.ref_spread_m * 1000:.1f} mm spread")
        lines.append(f"map verification: fitness {self.map_fitness_pre:.3f} (motion-derived M) -> "
                     f"{self.map_fitness:.3f} after ICP, rmse {self.map_rmse * 1000:.1f} mm | "
                     f"ICP wanted to correct M by {self.icp_correction_deg:.3f} deg / "
                     f"{self.icp_correction_mm:.1f} mm")
        lines.append(f"rig pose at B's start (A odometry): {self.seed_offset_deg:.1f} deg / "
                     f"{self.seed_offset_m * 100:.0f} cm from identity")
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


def rotation_to_xyzw(r: np.ndarray) -> list[float]:
    """Unit quaternion (xyzw, w >= 0) of a rotation matrix."""
    # The eigenvector form stays accurate at every angle (no division by w).
    k = np.array(
        [
            [r[0, 0] - r[1, 1] - r[2, 2], r[0, 1] + r[1, 0], r[0, 2] + r[2, 0], r[2, 1] - r[1, 2]],
            [r[0, 1] + r[1, 0], r[1, 1] - r[0, 0] - r[2, 2], r[1, 2] + r[2, 1], r[0, 2] - r[2, 0]],
            [r[0, 2] + r[2, 0], r[1, 2] + r[2, 1], r[2, 2] - r[0, 0] - r[1, 1], r[1, 0] - r[0, 1]],
            [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], np.trace(r)],
        ]
    )
    q = np.linalg.eigh(k)[1][:, -1]
    return [float(v) for v in (q if q[3] >= 0 else -q)]


def result_json(result: CalibrationResult, source: str) -> dict:
    """--json-out document. The top-level keys are the ones the merged replay's
    --extrinsic-json reads (loadExtrinsics in src/dual-head-extrinsics.ts)."""
    return {
        "rotation_xyzw": rotation_to_xyzw(result.x_ab[:3, :3]),
        "translation_m": result.x_ab[:3, 3].tolist(),
        "source": source,
        "map_fitness": result.map_fitness,
        "map_rmse_m": result.map_rmse,
        "m_consistency_spread_deg": result.ref_spread_deg,
        "clean_windows": result.clean_windows,
        "total_windows": result.total_windows,
    }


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


def motion_windows(session_a, session_b, pairs, *, gap: int = 10):
    """Relative motions over gap-spaced pairs: (D_A, D_B, T_A, T_B, pair index).
    D_A = X D_B X^-1 must hold for the true extrinsic on every window."""
    for k in range(len(pairs) - gap):
        i0, j0, _ = pairs[k]
        i1, j1, _ = pairs[k + gap]
        if i1 > i0 and j1 > j0:
            d_a = inv(session_a[i0][1]) @ session_a[i1][1]
            d_b = inv(session_b[j0][1]) @ session_b[j1][1]
            yield d_a, d_b, session_a[i0][1], session_b[j0][1], k


def rigidity_filter(windows, *, max_rot_mismatch_deg: float = 3.0,
                    max_trans_rel_mismatch: float = 0.25, min_trans: float = 0.05):
    """Windows where both odometers agree the rig moved rigidly: rotation angles
    equal (frame-independent on a rigid rig), translation magnitudes equal.
    Divergence bursts on either side (measured: 174 deg claimed vs 0.9 deg real)
    are dropped here instead of poisoning the solve."""
    clean = []
    for d_a, d_b, t_a, t_b, k in windows:
        aa = rotation_angle(d_a[:3, :3])
        ab = rotation_angle(d_b[:3, :3])
        ta = float(np.linalg.norm(d_a[:3, 3]))
        tb = float(np.linalg.norm(d_b[:3, 3]))
        if abs(aa - ab) > np.deg2rad(max_rot_mismatch_deg):
            continue
        if max(ta, tb) > min_trans and abs(ta - tb) / max(ta, tb) > max_trans_rel_mismatch:
            continue
        clean.append((d_a, d_b, t_a, t_b, k))
    return clean


def hand_eye(windows, *, min_rotation_deg: float = 5.0) -> tuple[np.ndarray, float] | None:
    """X_AB from conjugate relative motions: D_A = X · D_B · X^-1.

    Rotation: log-maps conjugate as vectors, w_A = R_X w_B, solved by Procrustes
    (H = wa^T wb -> R = U V^T minimises ||R w_B - w_A||). Translation: from
    (R R_b R^T - I) t = R t_b - t_a per window, least squares. Returns
    (X_AB, axis_conditioning) or None if the rotations lack axis diversity.
    """
    rotating = [w for w in windows
                if np.rad2deg(rotation_angle(w[0][:3, :3])) >= min_rotation_deg]
    if len(rotating) < 3:
        return None
    wa = np.array([log_rotation(w[0][:3, :3]) for w in rotating])  # w_A = R_X w_B
    wb = np.array([log_rotation(w[1][:3, :3]) for w in rotating])
    norms = np.linalg.norm(np.vstack([wa, wb]), axis=0)
    if norms.min() / norms.max() < 0.05:
        return None
    u, s, vt = np.linalg.svd(wa.T @ wb)
    r_x = u @ vt
    if np.linalg.det(r_x) < 0:
        u[:, -1] *= -1
        r_x = u @ vt

    rows, rhs = [], []
    for d_a, d_b, *_ in windows:
        rb, tb_ = d_b[:3, :3], d_b[:3, 3]
        ta_ = d_a[:3, 3]
        rows.append(r_x @ rb @ r_x.T - np.eye(3))
        rhs.append(r_x @ tb_ - ta_)
    t_x, *_ = np.linalg.lstsq(np.vstack(rows), np.concatenate(rhs), rcond=None)
    x_ab = se3(r_x, t_x)
    return x_ab, (s[1] / s[0] if s[0] > 0 else 0.0)


def calibrate(session_a, session_b, *, stride: int = 2, voxel: float = 0.05,
              seed: np.ndarray | None = None) -> CalibrationResult:
    """Hand-eye primary (rigidity-gated windows), map ICP verification.

    Measured on the first two room captures: server-side odometry on a handheld
    dual head diverges in bursts (no deskew on one or both channels), which makes
    seeded map-to-map ICP the weak link — a boxy room under a bad seed converges
    to symmetry flips. Rigidity-gated hand-eye uses only windows where both
    odometers agree the rig moved rigidly, and needs no seed at all; the map
    alignment M = T_A(t) · X · T_B(t)^-1 then must be constant over the clean
    windows (its spread is the stability metric), and ICP against that M is a
    geometric cross-check, not the estimator.
    """
    if seed is None:
        seed = se3(NOMINAL_R_AB, NOMINAL_T_AB)

    b_start = min(range(len(session_a)),
                  key=lambda k: abs(session_a[k][0] - session_b[0][0]))
    t0 = session_a[b_start][1]
    seed_m = t0 @ seed

    pairs = active_pairs(session_a, session_b, pair_sessions(session_a, session_b))
    if not pairs:
        raise SystemExit("no paired-motion window found — the walk never overlaps both sessions")

    windows = list(motion_windows(session_a, session_b, pairs))
    clean = rigidity_filter(windows)
    if len(clean) < 5:
        raise SystemExit(f"only {len(clean)} rigid motion windows of {len(windows)} — "
                         "recapture with slower, smoother motion")

    he = hand_eye(clean)
    if he is None:
        raise SystemExit("hand-eye refused: rotation axes too one-dimensional "
                         "(yaw-only walk) and map ICP is untrustworthy on this data — "
                         "recapture with pitch/roll variety")
    x_ab, conditioning = he

    # world-alignment consistency: M = T_A · X · T_B^-1 must be constant over clean windows
    ms = np.array([t_a @ x_ab @ inv(t_b) for _, _, t_a, t_b, _ in clean])
    ref = np.median(ms, axis=0)
    m_spread_deg = max(np.rad2deg(rotation_delta(m[:3, :3], ref[:3, :3])) for m in ms)
    m_spread_m = max(float(np.linalg.norm(m[:3, 3] - ref[:3, 3])) for m in ms)

    # geometric verification: maps built from the active window, B-map under the
    # motion-derived M, then ICP allowed to refine — a large refinement says the
    # hand-eye X disagrees with the geometry
    ia = sorted({p[0] for p in pairs})
    ib = sorted({p[1] for p in pairs})
    map_a = build_map([session_a[i] for i in ia], stride=stride, voxel=voxel)
    map_b = build_map([session_b[j] for j in ib], stride=stride, voxel=voxel)
    import open3d as o3d
    def fitness_under(T):
        source = o3d.geometry.PointCloud(); source.points = o3d.utility.Vector3dVector(map_b)
        target = o3d.geometry.PointCloud(); target.points = o3d.utility.Vector3dVector(map_a)
        ev = o3d.pipelines.registration.evaluate_registration(source, target, 0.06, T)
        return ev.fitness
    fit_pre = fitness_under(ref)
    m_icp, fit_post, rmse = icp_align(map_a, map_b, ref)
    corr = m_icp @ inv(ref)
    icp_corr_deg = np.rad2deg(rotation_angle(corr[:3, :3]))
    icp_corr_mm = float(np.linalg.norm(corr[:3, 3])) * 1000

    return CalibrationResult(
        x_ab=x_ab,
        map_fitness=float(fit_post),
        map_rmse=float(rmse),
        ref_spread_deg=float(m_spread_deg),
        ref_spread_m=float(m_spread_m),
        handeye_axis_ratio=float(conditioning),
        seed_offset_deg=float(np.rad2deg(rotation_angle(t0[:3, :3]))),
        seed_offset_m=float(np.linalg.norm(t0[:3, 3])),
        map_fitness_pre=float(fit_pre),
        icp_correction_deg=float(icp_corr_deg),
        icp_correction_mm=float(icp_corr_mm),
        clean_windows=len(clean),
        total_windows=len(windows),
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
    print(f"  M-consistency spread: {result.ref_spread_deg:.4f} deg / {result.ref_spread_m * 1000:.2f} mm")
    print(f"  map verification: ICP wanted to correct M by "
          f"{result.icp_correction_deg:.4f} deg / {result.icp_correction_mm:.2f} mm "
          f"(fitness {result.map_fitness_pre:.3f} -> {result.map_fitness:.3f})")
    assert np.rad2deg(rotation_delta(result.x_ab[:3, :3], true_x_ab[:3, :3])) < 0.5, "rotation recovery failed"
    assert np.linalg.norm(result.x_ab[:3, 3] - true_x_ab[:3, 3]) < 0.02, "translation recovery failed"
    assert result.ref_spread_deg < 0.1 and result.ref_spread_m < 0.001, "M consistency failed"
    assert result.icp_correction_deg < 0.2 and result.icp_correction_mm < 10, "map verification failed"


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
        source = f"pcv_align.dual_calibrate: {args.log_a or args.session_a} / {args.log_b or args.session_b}"
        with open(args.json_out, "w") as f:
            json.dump(result_json(result, source), f, indent=2)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
