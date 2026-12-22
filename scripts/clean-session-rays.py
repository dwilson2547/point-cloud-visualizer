#!/usr/bin/env python3
"""Offline ray-traversal cleaner for point-cloud-visualizer sessions.

Reads a session's lossless .log (respecting any .trim.json and pose corrections),
accumulates per-voxel hits and ray pass-throughs (free-space observations where a
later ray shoots *through* a voxel to hit a surface behind it), and reports the
hit/pass-through histogram. Optionally writes a cleaned session (--out-session)
or PLY (--out-ply) keeping only voxels with:
    hits >= min_hits  AND  pass_throughs <= hits * max_pass_ratio

--out-mask additionally writes a compact binary mask of the shot-through voxels
(PCVR v1: global-grid i32 x,y,z per voxel, grouped by chunk) that the server
applies at SERVE time behind the viewer's ray-clean toggle — the durable log,
chunk files, and PLY/log exports are untouched. Serve-time masking requires
--voxel-size to match the server's fuse voxel grid (0.04 m default).
"""

from __future__ import annotations

import argparse
import json
import sqlite3
import struct
import zlib
from pathlib import Path
import time

import numpy as np

LOG_MAGIC = 0x4C564350
Q4_METERS = 0.004


def quat_to_mat(q: list[float]) -> np.ndarray:
    x, y, z, w = q
    return np.array(
        [
            [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
            [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
            [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def load_trim(data_dir: Path, session_id: str) -> tuple[int | None, int | None]:
    safe = "".join(c if c.isalnum() or c in "._-" else "_" for c in session_id)
    trim_path = data_dir / "poses" / f"{safe}.trim.json"
    if not trim_path.exists():
        return None, None
    doc = json.loads(trim_path.read_text(encoding="utf-8"))
    return doc.get("min_sequence"), doc.get("max_sequence")


def load_fused_poses(data_dir: Path, session_id: str) -> dict[int, dict]:
    db_path = data_dir / "metadata.sqlite"
    if not db_path.exists():
        return {}
    conn = sqlite3.connect(str(db_path))
    try:
        rows = conn.execute(
            "SELECT sequence, fused_pose FROM batches WHERE session_id = ?", (session_id,)
        ).fetchall()
        return {int(seq): json.loads(pose_json) for seq, pose_json in rows}
    except sqlite3.Error:
        return {}
    finally:
        conn.close()


def decode_batch_points(payload: bytes, fmt: str) -> tuple[np.ndarray, np.ndarray]:
    if fmt == "xyzi_q4_v2":
        dt = np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("i", "u1")], align=False)
        arr = np.frombuffer(payload, dtype=dt)
        pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64) * Q4_METERS
        inten = arr["i"].astype(np.uint16) << 8
        return pts, inten
    dt = np.dtype(
        [
            ("x", "<f4"),
            ("y", "<f4"),
            ("z", "<f4"),
            ("r", "u1"),
            ("g", "u1"),
            ("b", "u1"),
            ("i", "<u2"),
            ("pad", "u1"),
        ],
        align=False,
    )
    arr = np.frombuffer(payload, dtype=dt)
    pts = np.column_stack([arr["x"], arr["y"], arr["z"]]).astype(np.float64)
    return pts, arr["i"]


def pack_voxels(ijk: np.ndarray) -> np.ndarray:
    """Pack int64 (N, 3) voxel coords (in [-2^20, 2^20)) into uint64 keys."""
    bias = 1 << 20
    x = (ijk[:, 0].astype(np.uint64) + bias) & 0x1FFFFF
    y = (ijk[:, 1].astype(np.uint64) + bias) & 0x1FFFFF
    z = (ijk[:, 2].astype(np.uint64) + bias) & 0x1FFFFF
    return (x << 42) | (y << 21) | z


def iter_log_batches(log_path: Path, min_seq: int | None, max_seq: int | None):
    with log_path.open("rb") as f:
        while True:
            hdr_b = f.read(16)
            if len(hdr_b) < 16:
                break
            magic, hlen, plen, _ = struct.unpack("<IIII", hdr_b)
            if magic != LOG_MAGIC:
                break
            hdr = json.loads(f.read(hlen).decode("utf-8"))
            payload = f.read(plen)
            if len(payload) < plen:
                break
            seq = hdr["sequence"]
            if min_seq is not None and seq < min_seq:
                continue
            if max_seq is not None and seq > max_seq:
                continue
            yield hdr, payload


def main() -> None:
    parser = argparse.ArgumentParser(description="Offline ray-traversal cleaner for PCV sessions.")
    parser.add_argument("--session-id", required=True)
    parser.add_argument("--data-dir", default="data")
    parser.add_argument("--voxel-size", type=float, default=0.06, help="Ray-grid voxel size in meters (default: 0.06)")
    parser.add_argument("--min-hits", type=int, default=2, help="Minimum hits to keep a voxel (default: 2)")
    parser.add_argument(
        "--max-pass-ratio",
        type=float,
        default=2.0,
        help="Drop voxel if pass_throughs > hits * max_pass_ratio (default: 2.0)",
    )
    parser.add_argument("--ray-stride", type=int, default=2, help="Subsample rays by N for speed (default: 2)")
    parser.add_argument("--max-ray-range", type=float, default=15.0, help="Max ray length in meters (default: 15.0)")
    parser.add_argument(
        "--max-batches", type=int, default=None, help="Use only the first N batches (for timing a long session)"
    )
    parser.add_argument("--out-ply", help="Optional output ASCII/binary PLY path")
    parser.add_argument("--out-log", help="Optional cleaned .log path (filters original batches)")
    parser.add_argument(
        "--out-mask",
        help="Optional non-destructive serve-time mask path (e.g. <data-dir>/poses/<session>.raymask.bin). "
        "Masked voxels are dropped by the server at serve time behind the viewer's ray-clean toggle; "
        "the .log and chunk files are never modified. Requires --voxel-size to equal the server's "
        "fuse voxel size (0.04 m).",
    )
    parser.add_argument(
        "--out-json",
        help="Optional machine-readable run summary JSON path (pipeline-run records consume this).",
    )
    args = parser.parse_args()

    t_start = time.time()
    data_dir = Path(args.data_dir)
    log_path = data_dir / "log" / f"{args.session_id}.log"
    if not log_path.exists():
        raise SystemExit(f"Log not found: {log_path}")

    min_seq, max_seq = load_trim(data_dir, args.session_id)
    fused_poses = load_fused_poses(data_dir, args.session_id)
    vsz = args.voxel_size

    # Pass 1: accumulate hits and mean world points per voxel.
    print(f"Pass 1: accumulating hits from {args.session_id} (trim={min_seq}..{max_seq}, voxel={vsz}m)...")
    # Memory: world points are kept as float32 for pass 2 (12 B/point), and hits are
    # reduced to per-voxel counts every PARTIAL_BATCHES batches instead of holding
    # every point's key and float64 position at once. The old all-at-once version
    # needed roughly 10 GB for the 116M-point joined walk walk-2026-12-20-221715,
    # more than the Wyse 5070 has.
    PARTIAL_BATCHES = 200
    want_centroids = bool(args.out_ply)
    batches = []
    pending_keys: list[np.ndarray] = []
    pending_pts: list[np.ndarray] = []
    part_keys: list[np.ndarray] = []
    part_counts: list[np.ndarray] = []
    part_sums: list[np.ndarray] = []

    def flush_pending() -> None:
        if not pending_keys:
            return
        keys = np.concatenate(pending_keys)
        uk, inv, cnt = np.unique(keys, return_inverse=True, return_counts=True)
        part_keys.append(uk)
        part_counts.append(cnt.astype(np.int64))
        if want_centroids:
            pts = np.concatenate(pending_pts).astype(np.float64)
            part_sums.append(np.stack([np.bincount(inv, weights=pts[:, a], minlength=len(uk)) for a in range(3)], axis=1))
        pending_keys.clear()
        pending_pts.clear()

    for hdr, payload in iter_log_batches(log_path, min_seq, max_seq):
        if args.max_batches is not None and len(batches) >= args.max_batches:
            break
        pose = fused_poses.get(hdr["sequence"], hdr["pose"])
        pts, _ = decode_batch_points(payload, hdr.get("point_format", "xyz_rgb_i_v1"))
        if len(pts) == 0:
            continue
        R = quat_to_mat(pose["rotation_xyzw"])
        t = np.asarray(pose["translation_m"], dtype=np.float64)
        wpts = pts @ R.T + t
        ijk = np.floor(wpts / vsz).astype(np.int64)
        pending_keys.append(pack_voxels(ijk))
        wpts32 = wpts.astype(np.float32)
        if want_centroids:
            pending_pts.append(wpts32)
        batches.append((t, wpts32))
        if len(pending_keys) >= PARTIAL_BATCHES:
            flush_pending()
    flush_pending()

    if not batches:
        raise SystemExit("No batches matched.")

    all_keys = np.concatenate(part_keys)
    uniq_keys, inv = np.unique(all_keys, return_inverse=True)
    hit_counts = np.bincount(inv, weights=np.concatenate(part_counts), minlength=len(uniq_keys)).astype(np.int64)
    centroids = None
    if want_centroids:
        sums = np.concatenate(part_sums)
        centroids = np.stack([np.bincount(inv, weights=sums[:, a], minlength=len(uniq_keys)) for a in range(3)], axis=1)
        centroids /= hit_counts[:, None]
        del sums
    del all_keys, inv, part_keys, part_counts, part_sums
    print(f"  {len(batches)} batches -> {len(uniq_keys):,} occupied voxels ({time.time() - t_start:.1f}s)", flush=True)

    # Pass 2: march rays from sensor origin to (endpoint - 2*vsz) and count pass-throughs on occupied voxels.
    print(f"Pass 2: ray-traversal pass-throughs (stride={args.ray_stride}, max_range={args.max_ray_range}m)...")
    pass_counts = np.zeros(len(uniq_keys), dtype=np.int64)
    margin = max(2.0 * vsz, 0.12)
    step = vsz * 0.9

    for bi, (origin, wpts) in enumerate(batches):
        if bi and bi % 100 == 0:
            print(f"  {bi}/{len(batches)} batches ({time.time() - t_start:.0f}s)", flush=True)
        sub = wpts[:: args.ray_stride].astype(np.float64)
        vec = sub - origin
        dists = np.linalg.norm(vec, axis=1)
        valid = (dists > margin + vsz) & (dists <= args.max_ray_range)
        if not valid.any():
            continue
        vec = vec[valid]
        dists = dists[valid]
        dirs = vec / dists[:, None]
        # March in steps along each ray; group by quantized step count up to max_dist.
        end_dists = dists - margin
        max_steps = int(np.floor(end_dists.max() / step))
        for s in range(1, max_steps + 1):
            d = s * step
            active = end_dists >= d
            if not active.any():
                break
            sample_pts = origin + dirs[active] * d
            ijk = np.floor(sample_pts / vsz).astype(np.int64)
            skeys = pack_voxels(ijk)
            idx = np.searchsorted(uniq_keys, skeys)
            in_bounds = idx < len(uniq_keys)
            idx = idx[in_bounds]
            skeys = skeys[in_bounds]
            matched = uniq_keys[idx] == skeys
            if matched.any():
                np.add.at(pass_counts, idx[matched], 1)

    keep = (hit_counts >= args.min_hits) & (pass_counts <= hit_counts * args.max_pass_ratio)
    print(f"\nResults ({time.time() - t_start:.1f}s):")
    print(f"  Total occupied voxels:  {len(uniq_keys):,}")
    print(f"  Kept static voxels:     {int(keep.sum()):,} ({100.0 * keep.mean():.1f}%)")
    print(f"  Removed (<min_hits):    {int((hit_counts < args.min_hits).sum()):,}")
    print(
        f"  Removed (shot-through): {int(((hit_counts >= args.min_hits) & ~keep).sum()):,}"
    )

    if args.out_ply:
        kept_pts = centroids[keep].astype(np.float32)
        out_ply = Path(args.out_ply)
        out_ply.parent.mkdir(parents=True, exist_ok=True)
        header = (
            "ply\nformat binary_little_endian 1.0\n"
            f"element vertex {len(kept_pts)}\n"
            "property float x\nproperty float y\nproperty float z\nend_header\n"
        ).encode("ascii")
        out_ply.write_bytes(header + kept_pts.tobytes())
        print(f"  Wrote PLY: {out_ply} ({len(kept_pts):,} vertices)")

    if args.out_log:
        out_log = Path(args.out_log)
        out_log.parent.mkdir(parents=True, exist_ok=True)
        kept_keys = uniq_keys[keep]
        total_in = 0
        total_out = 0
        with out_log.open("wb") as out_f:
            for hdr, payload in iter_log_batches(log_path, min_seq, max_seq):
                pose = fused_poses.get(hdr["sequence"], hdr["pose"])
                fmt = hdr.get("point_format", "xyz_rgb_i_v1")
                pts, inten = decode_batch_points(payload, fmt)
                total_in += len(pts)
                R = quat_to_mat(pose["rotation_xyzw"])
                t = np.asarray(pose["translation_m"], dtype=np.float64)
                wpts = pts @ R.T + t
                ijk = np.floor(wpts / vsz).astype(np.int64)
                keys = pack_voxels(ijk)
                idx = np.searchsorted(kept_keys, keys)
                mask = (idx < len(kept_keys)) & (kept_keys[np.minimum(idx, len(kept_keys) - 1)] == keys)
                if not mask.any():
                    continue
                pts_k = pts[mask]
                inten_k = inten[mask]
                total_out += len(pts_k)
                q4 = np.empty(
                    len(pts_k),
                    dtype=np.dtype([("x", "<i2"), ("y", "<i2"), ("z", "<i2"), ("i", "u1")], align=False),
                )
                q4["x"] = np.clip(np.round(pts_k[:, 0] / Q4_METERS), -32768, 32767).astype("<i2")
                q4["y"] = np.clip(np.round(pts_k[:, 1] / Q4_METERS), -32768, 32767).astype("<i2")
                q4["z"] = np.clip(np.round(pts_k[:, 2] / Q4_METERS), -32768, 32767).astype("<i2")
                q4["i"] = (inten_k >> 8).astype("u1")
                new_payload = q4.tobytes()
                new_hdr = {**hdr, "point_count": len(pts_k), "point_format": "xyzi_q4_v2", "pose": pose}
                hdr_bytes = json.dumps(new_hdr, separators=(",", ":")).encode("utf-8")
                crc = zlib.crc32(new_payload, zlib.crc32(hdr_bytes)) & 0xFFFFFFFF
                out_f.write(struct.pack("<IIII", LOG_MAGIC, len(hdr_bytes), len(new_payload), crc))
                out_f.write(hdr_bytes)
                out_f.write(new_payload)
        print(f"  Wrote cleaned log: {out_log} ({total_out:,} / {total_in:,} points kept)")

    if args.out_mask:
        # Non-destructive serve-time mask: the voxels removed by the SHOT-THROUGH
        # rule only (min_hits stays a live serve-time knob, so the mask and the
        # hits filter compose). PCVR v1 layout (little-endian):
        #   u32 magic 'PCVR' | u32 version 1 | f64 voxel_size_m
        #   u32 chunk_count | per chunk: u8 key_len, key bytes, u32 voxel_count,
        #   then voxel_count * (i32 x, i32 y, i32 z) on the global fuse grid.
        # The server re-derives its per-chunk voxel keys from the same grid.
        shot = (hit_counts >= args.min_hits) & ~keep
        if shot.any():
            removed_ijk = np.stack(
                [
                    (uniq_keys[shot] >> 42 & 0x1FFFFF).astype(np.int64) - (1 << 20),
                    (uniq_keys[shot] >> 21 & 0x1FFFFF).astype(np.int64) - (1 << 20),
                    (uniq_keys[shot] & 0x1FFFFF).astype(np.int64) - (1 << 20),
                ],
                axis=1,
            )
        else:
            removed_ijk = np.empty((0, 3), dtype=np.int64)
        # Group by the server's 2 m chunk keys: floor(world coord / 2) per axis.
        chunk_of = np.floor(removed_ijk * vsz / 2.0).astype(np.int64)
        packed = chunk_of[:, 0] * (1 << 42) + (chunk_of[:, 1] + (1 << 20)) * (1 << 21) + (chunk_of[:, 2] + (1 << 20))
        order = np.argsort(packed, kind="stable")
        packed = packed[order]
        removed_ijk = removed_ijk[order]
        chunk_of = chunk_of[order]
        uniq_packed, starts = np.unique(packed, return_index=True)
        starts = list(starts) + [len(packed)]
        out_mask = Path(args.out_mask)
        out_mask.parent.mkdir(parents=True, exist_ok=True)
        with out_mask.open("wb") as mf:
            mf.write(struct.pack("<IId", 0x52564350, 1, vsz))
            mf.write(struct.pack("<I", len(uniq_packed)))
            for k in range(len(uniq_packed)):
                cx = int(chunk_of[starts[k], 0])
                cy = int(chunk_of[starts[k], 1])
                cz = int(chunk_of[starts[k], 2])
                vox = removed_ijk[starts[k] : starts[k + 1]]
                key = f"{cx}_{cy}_{cz}".encode("utf-8")
                mf.write(struct.pack("<B", len(key)))
                mf.write(key)
                mf.write(struct.pack("<I", len(vox)))
                mf.write(vox.astype("<i4").tobytes())
        print(
            f"  Wrote serve-time mask: {out_mask} ({len(removed_ijk):,} shot-through voxels "
            f"in {len(uniq_packed)} chunks, voxel={vsz}m)"
        )

    if args.out_json:
        # Machine-readable summary for the pipeline-run record (P0-2): the
        # server's clean stage parses this instead of scraping stdout.
        total_voxels = int(len(uniq_keys))
        kept_voxels = int(keep.sum())
        out_json = Path(args.out_json)
        out_json.parent.mkdir(parents=True, exist_ok=True)
        out_json.write_text(
            json.dumps(
                {
                    "session_id": args.session_id,
                    "voxel_size_m": vsz,
                    "params": {
                        "min_hits": args.min_hits,
                        "max_pass_ratio": args.max_pass_ratio,
                        "ray_stride": args.ray_stride,
                        "max_ray_range_m": args.max_ray_range,
                    },
                    "total_voxels": total_voxels,
                    "kept_voxels": kept_voxels,
                    "removed_min_hits": int((hit_counts < args.min_hits).sum()),
                    "removed_shot_through": int(((hit_counts >= args.min_hits) & ~keep).sum()),
                    "removed_pct": round(100.0 * (1.0 - keep.mean()), 2) if total_voxels else 0.0,
                    "duration_s": round(time.time() - t_start, 2),
                    "mask_path": str(Path(args.out_mask)) if args.out_mask else None,
                    "trim": {"min_sequence": min_seq, "max_sequence": max_seq},
                }
            ),
            encoding="utf-8",
        )
        print(f"  Wrote run summary: {out_json}")


if __name__ == "__main__":
    main()
