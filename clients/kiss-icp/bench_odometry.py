"""Time KISS-ICP per spin on this machine, from a raw capture journal.

Answers "can this box run odometry at the sensor's rate?" for a candidate capture
host (Wyse 3040, Wyse 5070, ...): it replays a journal written by the server's raw
inlet (src/raw-journal.ts) through the same Python SpinAssembler and the same
KISS-ICP settings the server's odometry worker uses (min range 0.5 m, max range
100 m, voxel 0.25 m), and reports per-spin wall time. It does not run the IMU
deskew/gravity path; KISS-ICP's own deskew stands in for it.

Usage (from clients/kiss-icp):
  taskset -c 0 .venv/bin/python bench_odometry.py --journal ../../data/log/<id>.raw \
      [--spins 1500] [--threads 1]

The budget is one spin's duration: at 600 rpm a spin is ~93 ms per lidar.
"""

from __future__ import annotations

import argparse
import json
import platform
import statistics
import struct
import time
from pathlib import Path

import numpy as np
from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP

from pcv_kiss_icp.vlp16 import LaserCalibration, SpinAssembler

JOURNAL_MAGIC = 0x4A564350  # 'PCVJ'
FRAME_MAGIC = 0x46564350  # 'PCVF'
KIND_LIDAR = 1  # tagged envelope kind for a VLP-16 data packet
VLP16_PACKET_BYTES = 1206


def read_journal(path: Path):
    """Yield (header, iterator of lidar packets) from a raw capture journal."""
    handle = path.open("rb")
    fixed = handle.read(24)
    magic, _version, length_hi = struct.unpack_from("<IHH", fixed, 0)
    (length_lo,) = struct.unpack_from("<I", fixed, 8)
    if magic != JOURNAL_MAGIC:
        raise ValueError(f"{path} is not a raw capture journal")
    header = json.loads(handle.read((length_hi << 16) + length_lo))
    tagged = bool(header.get("tagged"))

    def packets():
        while True:
            frame = handle.read(24)
            if len(frame) < 24:
                return
            frame_magic, length = struct.unpack_from("<II", frame, 0)
            if frame_magic != FRAME_MAGIC:
                return  # torn tail
            payload = handle.read(length)
            if len(payload) < length:
                return
            if tagged:
                if payload[0] != KIND_LIDAR:
                    continue
                payload = payload[1:]
            if len(payload) == VLP16_PACKET_BYTES:
                yield payload

    return header, packets()


def calibration_from_header(header: dict) -> list[LaserCalibration]:
    lasers = header["create_raw_capture"]["calibration"]["lasers"]
    return [
        LaserCalibration(
            laser_id=int(laser["laserId"]),
            vertical_degrees=float(laser["verticalDegrees"]),
            rotational_degrees=float(laser.get("rotationalDegrees", 0.0)),
            distance_offset_meters=float(laser.get("distanceOffsetMeters", 0.0)),
        )
        for laser in sorted(lasers, key=lambda item: item["laserId"])
    ]


def percentile(values: list[float], fraction: float) -> float:
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--journal", type=Path, required=True)
    parser.add_argument("--spins", type=int, default=1500, help="spins to time (0 = all)")
    parser.add_argument("--threads", type=int, default=1, help="KISS-ICP threads (0 = all)")
    parser.add_argument("--voxel-size", type=float, default=0.25)
    args = parser.parse_args()

    header, packets = read_journal(args.journal)
    assembler = SpinAssembler(calibration_from_header(header))

    config = load_config(None)
    config.data.min_range = 0.5
    config.data.max_range = 100.0
    config.mapping.voxel_size = args.voxel_size
    config.registration.max_num_threads = args.threads
    odometry = KissICP(config=config)

    assemble_ms: list[float] = []
    register_ms: list[float] = []
    raw_points: list[int] = []
    used_points: list[int] = []
    pending = time.perf_counter()
    for packet in packets:
        spins = assembler.add_packet(packet)
        if not spins:
            continue
        # Assembly time is charged to the spin it completes (decode of ~76 packets).
        assemble_ms.append((time.perf_counter() - pending) * 1000.0)
        for spin in spins:
            start = time.perf_counter()
            _frame, source = odometry.register_frame(
                spin.points.astype(np.float64), spin.timestamps.astype(np.float64)
            )
            register_ms.append((time.perf_counter() - start) * 1000.0)
            raw_points.append(len(spin.points))
            used_points.append(len(source))
        if args.spins and len(register_ms) >= args.spins:
            break
        pending = time.perf_counter()

    warm = register_ms[20:] or register_ms  # skip map warm-up
    print(f"host            {platform.node()} ({platform.processor() or platform.machine()})")
    print(f"journal         {args.journal.name}")
    print(f"threads         {args.threads}, voxel {args.voxel_size} m")
    print(f"spins timed     {len(register_ms)}")
    print(f"points/spin     raw median {int(statistics.median(raw_points))}, "
          f"registered median {int(statistics.median(used_points))}")
    print(f"register ms     median {statistics.median(warm):.1f}, "
          f"p95 {percentile(warm, 0.95):.1f}, max {max(warm):.1f}")
    print(f"assemble ms     median {statistics.median(assemble_ms):.1f} (Python decode, ~76 packets)")
    print(f"spin budget     ~93 ms per lidar at 600 rpm")


if __name__ == "__main__":
    main()
