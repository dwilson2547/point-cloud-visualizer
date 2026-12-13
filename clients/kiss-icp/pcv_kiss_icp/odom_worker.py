"""Server-side odometry worker for the raw VLP-16 inlet.

Reads a JSON-line + binary pipe protocol on stdin and writes the same framing on
stdout, so the TypeScript server can run KISS-ICP per session without speaking
Python itself:

    stdin:  {"type": "init", "min_range": 1.0, "max_range": 100.0, "voxel_size": 0.5,
             "imu": {"yaw_axis": "z", "sign": 1, "offset_us": -8760000.0},
             "imu_gravity": {"tau_ms": 1500}}
            {"type": "imu", "n": 40}
            <n*20 bytes of BNO085 wire records>          (init.imu/imu_gravity sessions only)
            {"type": "spin", "n": 22654, "t0_us": 1.2e9, "duration_us": 99996.0}
            <n*3 float32 LE xyz> <n float32 LE normalised timestamps>
    stdout: {"type": "ready"}
            {"type": "pose", "translation_m": [x, y, z], "rotation_xyzw": [...],
             "deskewed_n": m, "imu_deskew": true, "imu_gravity": true}
            <m*3 float32 LE deskewed xyz>

When init carries an "imu" block, gyro records buffered via "imu" messages are
integrated per spin to undo within-spin rotation (pcv_kiss_icp.deskew) and
KISS-ICP's internal deskew is disabled to avoid a double correction. When init
carries "imu_gravity", accelerometer records are low-passed into a gravity
reference and each spin's frame is levelled to it (pcv_kiss_icp.gravity) before
registration — independent of deskew, and it composes: gyro deskew first, then
gravity levelling. "imu_deskew"/"imu_gravity" in the pose header report, per spin,
whether each correction actually applied (an uncovered spin or a cold filter
falls back to the raw frame). Poses are sensor-to-world at the end of each spin,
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

from .deskew import IMU_RECORD_BYTES, GyroDeskewer
from .gravity import GravityAligner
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
            config.mapping.voxel_size = float(
                message.get("voxel_size") or config.data.max_range / 100.0
            )
            imu = message.get("imu")
            if imu:
                # Gyro integration replaces KISS-ICP's delta-extrapolated
                # compensation; leaving both on would double-correct the spin.
                config.data.deskew = False
                deskewer = GyroDeskewer(
                    yaw_axis=str(imu.get("yaw_axis", "z")),
                    sign=float(imu.get("sign", 1.0)),
                    offset_us=float(imu.get("offset_us", 0.0)),
                )
            else:
                deskewer = None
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
                aligned = aligner.align(frame)
                if aligned is not None:
                    frame = aligned
                    imu_gravity = True
            deskewed, _ = odometry.register_frame(frame, timestamps.astype(np.float64))
            translation, rotation = matrix_to_pose(odometry.last_pose)
            header = {
                "type": "pose",
                "translation_m": translation,
                "rotation_xyzw": rotation,
                "deskewed_n": int(deskewed.shape[0]),
                "imu_deskew": imu_deskew,
                "imu_gravity": imu_gravity,
            }
            stdout.write((json.dumps(header) + "\n").encode("utf-8"))
            if deskewed.shape[0]:
                stdout.write(np.ascontiguousarray(deskewed, dtype="<f4").tobytes())
            stdout.flush()
            continue

        raise RuntimeError(f"unknown message type: {kind!r}")


if __name__ == "__main__":
    main()
