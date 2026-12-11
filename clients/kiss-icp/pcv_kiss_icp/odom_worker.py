"""Server-side odometry worker for the raw VLP-16 inlet.

Reads a JSON-line + binary pipe protocol on stdin and writes the same framing on
stdout, so the TypeScript server can run KISS-ICP per session without speaking
Python itself:

    stdin:  {"type": "init", "min_range": 1.0, "max_range": 100.0, "voxel_size": 0.5}
            {"type": "spin", "n": 22654}
            <n*3 float32 LE xyz> <n float32 LE normalised timestamps>
    stdout: {"type": "ready"}
            {"type": "pose", "translation_m": [x, y, z], "rotation_xyzw": [...],
             "deskewed_n": m}
            <m*3 float32 LE deskewed xyz>

Poses are sensor-to-world at the end of each spin, identical in convention to the
standalone publisher (which this worker shares its odometry core with). A
malformed frame aborts the worker: the server restarts it and surfaces the error
on the ingest connection. Diagnostics go to stderr, never stdout.
"""

from __future__ import annotations

import json
import sys

from kiss_icp.config import load_config
from kiss_icp.kiss_icp import KissICP
import numpy as np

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
            odometry = KissICP(config)
            stdout.write((json.dumps({"type": "ready"}) + "\n").encode("utf-8"))
            stdout.flush()
            continue

        if kind == "spin":
            if odometry is None:
                raise RuntimeError("spin before init")
            count = int(message["n"])
            points = np.frombuffer(_read_exact(stdin, count * 12), dtype="<f4").reshape(-1, 3)
            timestamps = np.frombuffer(_read_exact(stdin, count * 4), dtype="<f4")
            deskewed, _ = odometry.register_frame(points.astype(np.float64), timestamps.astype(np.float64))
            translation, rotation = matrix_to_pose(odometry.last_pose)
            header = {
                "type": "pose",
                "translation_m": translation,
                "rotation_xyzw": rotation,
                "deskewed_n": int(deskewed.shape[0]),
            }
            stdout.write((json.dumps(header) + "\n").encode("utf-8"))
            if deskewed.shape[0]:
                stdout.write(np.ascontiguousarray(deskewed, dtype="<f4").tobytes())
            stdout.flush()
            continue

        raise RuntimeError(f"unknown message type: {kind!r}")


if __name__ == "__main__":
    main()
