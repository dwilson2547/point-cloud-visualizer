"""Server-side odometry worker for the raw VLP-16 inlet.

Reads a JSON-line + binary pipe protocol on stdin and writes the same framing on
stdout, so the TypeScript server can run KISS-ICP per session without speaking
Python itself:

    stdin:  {"type": "init", "min_range": 1.0, "max_range": 100.0, "voxel_size": 0.5,
             "imu": {"yaw_axis": "z", "sign": 1, "offset_us": -8760000.0},
             "imu_gravity": {"tau_ms": 1500},
             "lidar_from_imu_xyzw": [0, 0, 0, 1]}
            {"type": "imu", "n": 40}
            <n*20 bytes of BNO085 wire records>          (init.imu/imu_gravity sessions only)
            {"type": "spin", "n": 22654, "t0_us": 1.2e9, "duration_us": 99996.0}
            <n*3 float32 LE xyz> <n float32 LE normalised timestamps>
    stdout: {"type": "ready"}
            {"type": "pose", "translation_m": [x, y, z], "rotation_xyzw": [...],
             "deskewed_n": m, "imu_deskew": true, "imu_gravity": true, "gated": false,
             "gyro_bias": [bx, by, bz]}
            <m*3 float32 LE deskewed xyz>

When init carries an "imu" block, gyro records buffered via "imu" messages are
integrated per spin to undo within-spin rotation (pcv_kiss_icp.deskew) and
KISS-ICP's internal deskew is disabled to avoid a double correction. When init
carries "imu_gravity", accelerometer records are low-passed into a gravity
reference and each spin's frame is levelled to it (pcv_kiss_icp.gravity) before
registration — independent of deskew, and it composes: gyro deskew first, then
gravity levelling. "imu_deskew"/"imu_gravity" in the pose header report, per spin,
whether each correction actually applied (an uncovered spin or a cold filter
falls back to the raw frame). "lidar_from_imu_xyzw" is the IMU's mount rotation
(absent = axes aligned) and applies to both; with gravity levelling on, frames and
poses are then in the IMU's axes. Poses are sensor-to-world at the end of each spin,
identical in convention to the standalone publisher (which this worker shares its
odometry core with). A malformed frame aborts the worker: the server restarts it
and surfaces the error on the ingest connection. Diagnostics go to stderr, never
stdout.
"""

from __future__ import annotations

import json
import sys

from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP
import numpy as np

from .bias import GyroBiasEstimator
from .deskew import IMU_RECORD_BYTES, GyroDeskewer, mount_matrix
from .gravity import GravityAligner
from .imu_prior import register_frame_with_prior, rodrigues
from .publisher import matrix_to_pose


def _read_exact(stream, count: int) -> bytes:
    chunks = []
    remaining = count
    while remaining > 0:
        chunk = stream.read(remaining)
        if not chunk:
            raise EOFError(f"expected {count} bytes, stream ended after {count - remaining}")
        chunks.append(chunk)
        remaining -= len(chunk)
    return b"".join(chunks)


def _read_line(stream) -> dict:
    line = stream.readline()
    if not line:
        raise EOFError("control stream ended")
    return json.loads(line.decode("utf-8"))


def main() -> None:
    stdin = sys.stdin.buffer
    stdout = sys.stdout.buffer
    odometry: KissICP | None = None
    deskewer: GyroDeskewer | None = None
    aligner: GravityAligner | None = None
    prior_enabled = False
    gate_angle_deg = 8.0
    gate_translation_m = 0.25
    prev_spin_end_us: float | None = None
    min_range_m = 0.0
    max_range_m = float("inf")
    mount: np.ndarray | None = None  # lidar <- imu

    while True:
        try:
            message = _read_line(stdin)
        except EOFError:
            return
        kind = message.get("type")

        if kind == "init":
            config = load_config(None)
            config.data.min_range = float(message.get("min_range", 1.0))
            config.data.max_range = float(message.get("max_range", 100.0))
            min_range_m = config.data.min_range
            max_range_m = config.data.max_range
            config.mapping.voxel_size = float(
                message.get("voxel_size") or min(0.25, config.data.max_range / 100.0)
            )
            # Merged-dual odometry consumes clouds already gyro-deskewed per
            # sensor; KISS-ICP's internal deskew must stay off so it does not
            # double-correct the merged timestamps.
            if message.get("no_deskew"):
                config.data.deskew = False
            imu = message.get("imu")
            mount = mount_matrix(message.get("lidar_from_imu_xyzw"))
            if imu:
                # Gyro integration replaces KISS-ICP's delta-extrapolated
                # compensation; leaving both on would double-correct the spin.
                config.data.deskew = False
                deskewer = GyroDeskewer(
                    yaw_axis=str(imu.get("yaw_axis", "z")),
                    sign=float(imu.get("sign", 1.0)),
                    offset_us=float(imu.get("offset_us", 0.0)),
                    bias=GyroBiasEstimator(
                        tau_s=float(imu.get("bias_tau_ms", 10_000.0)) / 1000.0,
                        stationary_rad_s=float(imu.get("bias_stationary_rad_s", 0.01)),
                    ),
                    lidar_from_imu=mount,
                )
                yaw_axis_idx = "xyz".index(str(imu.get("yaw_axis", "z")))
            else:
                deskewer = None
            if imu:
                # The gyro integral between spin ends becomes the ICP prior, and
                # gross ICP corrections are rejected (coast on the prediction) —
                # the divergence guard KISS-ICP's stock pipeline lacks.
                prior_enabled = True
                gate_angle_deg = float(imu.get("gate_angle_deg", 8.0))
                gate_translation_m = float(imu.get("gate_translation_m", 0.25))
            gravity = message.get("imu_gravity")
            aligner = (
                GravityAligner(tau_ms=float(gravity.get("tau_ms", 1500.0))) if gravity else None
            )
            odometry = KissICP(config)
            stdout.write((json.dumps({"type": "ready"}) + "\n").encode("utf-8"))
            stdout.flush()
            continue

        if kind == "imu":
            if deskewer is None and aligner is None:
                raise RuntimeError("imu records without an imu/imu_gravity init block")
            count = int(message["n"])
            blob = _read_exact(stdin, count * IMU_RECORD_BYTES)
            if deskewer is not None:
                deskewer.add_records(blob)
            if aligner is not None:
                aligner.add_records(blob)
            continue

        if kind == "deskew":
            # Deskew-only request (merged-dual pipeline): correct a cloud's
            # within-spin rotation against the buffered gyro WITHOUT running
            # registration. offset_us overrides the init offset per call so
            # one worker can serve both sensors' clock offsets, and
            # lidar_from_imu_xyzw overrides the init mount the same way (the two
            # lidars sit at different angles to the one IMU). applied=False
            # echoes the points unchanged (gyro did not cover the window).
            if deskewer is None:
                raise RuntimeError("deskew without an imu init block")
            count = int(message["n"])
            points = np.frombuffer(_read_exact(stdin, count * 12), dtype="<f4").reshape(-1, 3)
            timestamps = np.frombuffer(_read_exact(stdin, count * 4), dtype="<f4")
            offset = message.get("offset_us")
            corrected = deskewer.deskew(
                points.astype(np.float64),
                timestamps.astype(np.float64),
                float(message.get("t0_us", 0.0)),
                float(message.get("duration_us", 0.0)),
                offset_us=None if offset is None else float(offset),
                lidar_from_imu=mount_matrix(message.get("lidar_from_imu_xyzw")),
            )
            applied = corrected is not None
            frame = corrected if applied else points.astype(np.float64)
            header = {
                "type": "deskewed",
                "deskewed_n": int(frame.shape[0]),
                "applied": bool(applied),
            }
            stdout.write((json.dumps(header) + "\n").encode("utf-8"))
            stdout.write(np.ascontiguousarray(frame, dtype="<f4").tobytes())
            stdout.flush()
            continue

        if kind == "spin":
            if odometry is None:
                raise RuntimeError("spin before init")
            count = int(message["n"])
            points = np.frombuffer(_read_exact(stdin, count * 12), dtype="<f4").reshape(-1, 3)
            timestamps = np.frombuffer(_read_exact(stdin, count * 4), dtype="<f4")
            frame = points.astype(np.float64)
            imu_deskew = False
            if deskewer is not None:
                corrected = deskewer.deskew(
                    frame,
                    timestamps.astype(np.float64),
                    float(message.get("t0_us", 0.0)),
                    float(message.get("duration_us", 0.0)),
                )
                if corrected is not None:
                    frame = corrected
                    imu_deskew = True
            imu_gravity = False
            if aligner is not None:
                # A tilted lidar is first turned into the IMU's axes, which are level
                # on the head. From here on (cold start, levelling, yaw prior, map) it
                # is the same as an upright lidar. Levelling straight from the tilted
                # axes would start the map tilted until the filter is warm, and would
                # turn head tilt into yaw the prior knows nothing about.
                if mount is not None:
                    frame = frame @ mount  # row vectors: mount transposed, lidar -> imu
                aligned = aligner.align(frame)
                if aligned is not None:
                    frame = aligned
                    imu_gravity = True
            # Range gate. KISS-ICP's preprocessor owns min/max range but is an
            # identity pass while its own deskew is disabled (our gyro deskew
            # replaces it), so the configured bounds were never applied. Applied
            # here, after deskew and levelling (both pure rotations about the
            # sensor origin, so the radius is unchanged). Close-range returns off
            # the rig and operator are rigid with the sensor — ICP tries to match
            # them against the map and explains the mismatch as sensor motion, and
            # they smear into the fused scene — so they are cut from registration
            # and from the emitted frame alike.
            if min_range_m > 0.0 or max_range_m < float("inf"):
                radii = np.sqrt(np.einsum("ij,ij->i", frame, frame))
                keep = (radii >= min_range_m) & (radii <= max_range_m)
                if not keep.all():
                    frame = frame[keep]
                    timestamps = timestamps[keep]
            # IMU-propagated prior: rotation from the gyro integral between the
            # previous and current spin ends; translation carried from the last
            # accepted motion. Falls back to KISS-ICP's constant velocity when the
            # gyro does not cover the window.
            gated = False
            if prior_enabled and odometry is not None:
                spin_start_us = float(message.get("t0_us", 0.0))
                rotation = (
                    deskewer.rotation_between(prev_spin_end_us, spin_start_us)
                    if deskewer is not None and prev_spin_end_us is not None
                    else None
                )
                imu_delta = None
                if rotation is not None:
                    # Gravity levelling flattens every frame's tilt away before
                    # registration, so two levelled frames can only differ in
                    # yaw — the prior must not re-inject the pitch/roll the
                    # leveller removed (they fought, and ICP cleaned up the
                    # difference badly per spin: the faceted "dodecahedron"
                    # room captures). Project the gyro rotation onto the yaw
                    # axis when the leveller runs; the full 3-axis prior is
                    # only coherent without levelling.
                    if aligner is not None:
                        # The frame is in IMU axes here (see above), so is the prior.
                        rotation = rotation.copy() if mount is None else mount.T @ rotation
                        for i in range(3):
                            if i != yaw_axis_idx:
                                rotation[i] = 0.0
                    imu_delta = np.eye(4)
                    imu_delta[:3, :3] = rodrigues(rotation)
                    imu_delta[:3, 3] = odometry.last_delta[:3, 3]
                frame, _, gated = register_frame_with_prior(
                    odometry,
                    frame,
                    timestamps.astype(np.float64),
                    imu_delta,
                    gate_angle_deg=gate_angle_deg,
                    gate_translation_m=gate_translation_m,
                    yaw_only=imu_gravity,
                )
                prev_spin_end_us = spin_start_us
            else:
                frame, _ = odometry.register_frame(frame, timestamps.astype(np.float64))
            translation, rotation = matrix_to_pose(odometry.last_pose)
            header = {
                "type": "pose",
                "translation_m": translation,
                "rotation_xyzw": rotation,
                "deskewed_n": int(frame.shape[0]),
                "imu_deskew": imu_deskew,
                "imu_gravity": imu_gravity,
                "gated": gated,
                "gyro_bias": (
                    [float(v) for v in deskewer.bias.bias] if deskewer is not None and deskewer.bias else None
                ),
            }
            stdout.write((json.dumps(header) + "\n").encode("utf-8"))
            if frame.shape[0]:
                stdout.write(np.ascontiguousarray(frame, dtype="<f4").tobytes())
            stdout.flush()
            continue

        raise RuntimeError(f"unknown message type: {kind!r}")


if __name__ == "__main__":
    main()
