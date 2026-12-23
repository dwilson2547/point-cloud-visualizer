"""RKO-LIO behind the pipe protocol of the KISS-ICP worker (pcv_kiss_icp/odom_worker.py), so that
src/odom-worker.ts can drive either.

What is different from that worker:
- A spin must come UNCORRECTED, with the time of every point: RKO-LIO deskews itself, from the
  gyro, the accelerometer and its own speed. Correcting it first would turn it back twice.
- Points must be in the IMU's axes, with the origin at lidar A.
- The pose, and the points that come back, are for the END of the spin.
- IMU records are needed, the accelerometer's included, up to the end of each spin before it is sent.
  "imu_deskew" in the answer says whether they covered it.
- "gated" means the spin was not placed: the pose is the last good one and no points come back.
  With "imu_deskew" false it came before the IMU's first record; otherwise RKO-LIO refused it.

Settings come from the init message (min_range, max_range, voxel_size, imu.offset_us) and from
the command line: --param <name>=<value> for any field of rko_lio.config.LIOConfig.
"""

from __future__ import annotations

import argparse
from dataclasses import fields
import json
import os
import signal
import sys

import numpy as np
from rko_lio.config import LIOConfig
from rko_lio.lio import LIO
from rko_lio.rko_lio_pybind import InputError, RegistrationError

from .imu import IMU_RECORD_BYTES, MAX_IMU_GAP_US, ImuBuffer, Start

# For two VLP-16s indoors. RKO-LIO's own defaults (1 m voxels, thinned twice) lose the way
# in a house; docs/rko-lio.md has the sweep behind these.
INDOOR = {"voxel_size": 0.1, "double_downsample": False}


def parse_params(pairs: list[str]) -> dict:
    kinds = {field.name: type(field.default) for field in fields(LIOConfig)}
    params = {}
    for pair in pairs:
        name, _, text = pair.partition("=")
        if name not in kinds:
            raise ValueError(f"unknown parameter {name!r}; known: {', '.join(sorted(kinds))}")
        if name == "initialization_phase":
            raise ValueError("initialization_phase is done here instead, from a second of IMU data (imu.py)")
        if kinds[name] is bool:
            if text not in ("true", "false"):
                raise ValueError(f"{name} takes true or false, got {text!r}")
            params[name] = text == "true"
        else:
            params[name] = kinds[name](text)
    return params


class Odometry:
    def __init__(self, params: dict, offset_us: float, imu_position_m: np.ndarray):
        # Biases and tilt are taken from a second of data here; RKO-LIO's own
        # initialization has only the tenth of a second between two spins.
        self.lio = LIO(LIOConfig(**{**INDOOR, **params, "initialization_phase": False}))
        self.imu = ImuBuffer()
        self.offset_us = offset_us
        self.imu_position_m = imu_position_m
        self.began: Start | None = None
        self._first_t0_us = 0.0
        self._first_clock_us = 0.0
        self._fed_us = 0.0

    def register(self, points: np.ndarray, times: np.ndarray, t0_us: float, duration_us: float):
        """points: (n, 3), times: 0..1 over the spin. Returns pose (4x4), points as they were at
        the end of the spin, whether the IMU covered it, and whether the spin was refused."""
        if self.began is None:
            clock = self.imu.to_clock(t0_us + self.offset_us)
            if clock is None:
                return np.eye(4), np.empty((0, 3)), False, True
            # From here on by the lidar's own clock, which does not wrap.
            self._first_t0_us, self._first_clock_us = t0_us, clock
        start_us = self._first_clock_us + (t0_us - self._first_t0_us)
        end_us = start_us + duration_us
        if self.began is None:
            if start_us < self.imu.begins_us():
                return np.eye(4), np.empty((0, 3)), False, True
            self.began = self.imu.start(end_us)
            self._lidar_to_base = np.eye(4)
            self._lidar_to_base[:3, :3] = self.began.level_from_imu
            self._imu_to_base = self._lidar_to_base.copy()
            self._imu_to_base[:3, 3] = self.began.level_from_imu @ self.imu_position_m
            self._fed_us = start_us
            print(
                f"start: {'at rest' if self.began.at_rest else 'already moving, biases taken as zero'}, tilt "
                f"{np.degrees(np.arccos(np.clip(self.began.level_from_imu[2, 2], -1, 1))):.1f} deg, "
                f"accel bias {np.round(self.began.accel_bias, 3).tolist()} m/s2, "
                f"gyro bias {np.round(self.began.gyro_bias, 4).tolist()} rad/s",
                file=sys.stderr,
            )

        t, accel, gyro = self.imu.take(self._fed_us, end_us)
        for i in range(len(t)):
            self.lio.add_imu_measurement(
                accel[i] - self.began.accel_bias,
                gyro[i] - self.began.gyro_bias,
                int(t[i]) * 1000,
                self._imu_to_base,
            )
        # Its records are 5 ms apart, so 50 ms without one is a real hole.
        covered = bool(np.max(np.diff(np.concatenate([[self._fed_us], t, [end_us]]))) < MAX_IMU_GAP_US)
        self._fed_us = max(self._fed_us, end_us)

        point_ns = np.rint((start_us + times * duration_us) * 1000).astype(np.int64)
        refused = False
        cloud = np.empty((0, 3))
        try:
            # The spin's own start and end, not those of the points that were left in it: that is
            # up to where the IMU was fed, and an empty spin has none.
            cloud = self.lio.register_scan(
                points, point_ns, self._lidar_to_base, start_time_ns=int(start_us * 1000), end_time_ns=int(end_us * 1000)
            )
        except (InputError, RegistrationError) as error:
            refused = True
            print(f"spin at {(t0_us - self._first_t0_us) / 1e6:.1f} s refused: {error}", file=sys.stderr)
        return self.lio.pose(), cloud, covered, refused


def quaternion_xyzw(rotation: np.ndarray) -> list[float]:
    # The eigenvector form: good for every rotation, half turns included.
    m = rotation
    k = np.array(
        [
            [m[0, 0] - m[1, 1] - m[2, 2], 0, 0, 0],
            [m[0, 1] + m[1, 0], m[1, 1] - m[0, 0] - m[2, 2], 0, 0],
            [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], m[2, 2] - m[0, 0] - m[1, 1], 0],
            [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], m[0, 0] + m[1, 1] + m[2, 2]],
        ]
    )
    q = np.linalg.eigh(k)[1][:, -1]
    return (q if q[3] >= 0 else -q).tolist()


def _read_exact(stream, count: int) -> bytes:
    data = stream.read(count)
    if len(data) != count:
        raise EOFError(f"expected {count} bytes, stream ended after {len(data)}")
    return data


def serve(stdin, stdout, params: dict, imu_position_m: np.ndarray) -> None:
    odometry: Odometry | None = None

    def send(header: dict, body: bytes = b"") -> None:
        stdout.write((json.dumps(header) + "\n").encode("utf-8") + body)
        stdout.flush()

    while line := stdin.readline():
        message = json.loads(line)
        kind = message.get("type")
        if kind == "init":
            if "offset_us" not in (message.get("imu") or {}):
                raise RuntimeError("RKO-LIO needs the IMU and its clock offset to the lidar (imu.offset_us)")
            from_init = {
                name: float(message[name])
                for name in ("min_range", "max_range", "voxel_size")
                if message.get(name) is not None
            }
            odometry = Odometry({**from_init, **params}, float(message["imu"]["offset_us"]), imu_position_m)
            print(f"RKO-LIO settings: {odometry.lio.config.to_dict()}", file=sys.stderr)
            send({"type": "ready"})
        elif odometry is None:
            raise RuntimeError(f"{kind!r} before init")
        elif kind == "imu":
            odometry.imu.add(_read_exact(stdin, int(message["n"]) * IMU_RECORD_BYTES))
        elif kind == "spin":
            n = int(message["n"])
            points = np.frombuffer(_read_exact(stdin, n * 12), dtype="<f4").reshape(-1, 3).astype(np.float64)
            times = np.frombuffer(_read_exact(stdin, n * 4), dtype="<f4").astype(np.float64)
            pose, cloud, covered, refused = odometry.register(
                points, times, float(message["t0_us"]), float(message["duration_us"])
            )
            body = np.ascontiguousarray(cloud, dtype="<f4").tobytes()
            send(
                {
                    "type": "pose",
                    "translation_m": pose[:3, 3].tolist(),
                    "rotation_xyzw": quaternion_xyzw(pose[:3, :3]),
                    "deskewed_n": len(cloud),
                    "imu_deskew": bool(covered),
                    "imu_gravity": True,
                    "gated": refused,
                    "gyro_bias": odometry.began.gyro_bias.tolist() if odometry.began else None,
                },
                body,
            )
        else:
            raise RuntimeError(f"unknown message type: {kind!r}")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--param", action="append", default=[], metavar="NAME=VALUE")
    parser.add_argument(
        "--imu-position-m", default="0,0,0", help="the IMU from lidar A's origin, in the IMU's axes: x,y,z"
    )
    args = parser.parse_args()
    position = np.array([float(v) for v in args.imu_position_m.split(",")])
    if position.shape != (3,):
        parser.error("--imu-position-m takes x,y,z")

    # A lost ssh connection hangs up the whole process group; the run is to go on.
    signal.signal(signal.SIGHUP, signal.SIG_IGN)

    # RKO-LIO's C++ side logs to stdout, which is the protocol here. Keep the real one for
    # ourselves and send everything else that is printed to stderr.
    protocol = os.fdopen(os.dup(1), "wb")
    os.dup2(2, 1)
    serve(sys.stdin.buffer, protocol, parse_params(args.param), position)


if __name__ == "__main__":
    main()
