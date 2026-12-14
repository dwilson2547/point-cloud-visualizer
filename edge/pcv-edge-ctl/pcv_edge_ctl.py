#!/usr/bin/env python3
"""pcv-edge-ctl: the edge rig's control daemon (docs/phone-control.md).

Owns the ESP32's USB CDC port and splits its two payloads:

  - IMU records (kind 1-3, fixed 20 B — firmware/bno085_streamer) are
    re-served to the forwarder over TCP (--imu-tcp), so the forwarder no
    longer opens /dev/ttyACM0 itself. The wire bytes are unchanged, so the
    forwarder's existing resync logic is untouched.
  - "PCVEVT {json}" text lines carry phone commands relayed from the ESP32's
    BLE GATT server (the BlueZ agent's replacement — the NUC's Intel 8260
    could not accept LE connections). Commands dispatch through the SAME
    handlers as the retired agent (edge/pcv-bt-agent: wifi_scan/wifi_set,
    capture_start/stop via the forwarder unit, armed shutdown), and the
    merged status returns to the phone as "PCVSTS {json}" — which the ESP32
    pushes over BLE read/notify. The phone app (public/phone) is unchanged.

Transport notes: the firmware guarantees text lines only leave while the
IMU tx buffer is empty, so records and lines land on exact boundaries and
this parser can discriminate by first byte (0x01-0x03 = record, 'P' = line).

Stdlib only. Runs as root (netplan apply, systemctl, shutdown(8)).
Config: /etc/pcv/edge.conf (the same file pcv-bt-agent read — AgentConfig).
"""

from __future__ import annotations

import argparse
import json
import os
import struct
import selectors
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

IMU_RECORD_BYTES = 20
IMU_KINDS = (1, 2, 3)
LINE_PREFIX = b"PCVEVT "
STATUS_PREFIX = "PCVSTS "
STATUS_PERIOD_S = 1.0
COMMAND_QUEUE_MAX = 4
IMU_CLIENT_QUEUE_MAX_BYTES = 4 * 1024 * 1024


def log(message: str) -> None:
    print(f"{time.strftime('%H:%M:%S')} {message}", flush=True)


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", default="/etc/pcv/edge.conf")
    parser.add_argument("--port", default="/dev/ttyACM0")
    parser.add_argument("--imu-listen", default="127.0.0.1:8765",
                        help="host:port the forwarder dials with --imu-tcp")
    parser.add_argument("--agent-path", default="/opt/pcv-bt-agent",
                        help="where the reusable handlers/status modules live")
    args = parser.parse_args()

    # Reuse the agent's transport-agnostic core (deliberately BlueZ-free).
    sys.path.insert(0, args.agent_path)
    from pcv_bt_agent.handlers import CommandError, Handlers  # noqa: E402
    from pcv_bt_agent.status import AgentConfig, build_status  # noqa: E402

    config = AgentConfig.load(Path(args.config))
    state = Handlers(config)

    # Raw termios first — the default IXON software flow control treats bytes
    # 0x13/0x11 in the binary record stream as XOFF/XON and tears the stream
    # (the recorded "corrupt Linux serial" lesson; see the firmware README).
    subprocess.run(["stty", "-F", args.port, "raw", "-echo", "-ixon", "-ixoff"],
                   check=False)

    serial_file = open(args.port, "r+b", buffering=0)
    serial_fd = serial_file.fileno()

    serial_write_lock = threading.Lock()

    def send_status(override: dict | None = None) -> None:
        payload = json.loads(build_status(config, state, None).decode())
        if override:
            payload.update(override)
        line = STATUS_PREFIX + json.dumps(payload, separators=(",", ":")) + "\n"
        with serial_write_lock:
            try:
                os.write(serial_fd, line.encode())
            except OSError as error:
                log(f"serial write failed: {error}")

    # ---- IMU re-serve: one TCP client (the forwarder), bounded queue ----
    listener_host, _, listener_port = args.imu_listen.rpartition(":")
    listener = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    listener.bind((listener_host or "127.0.0.1", int(listener_port)))
    listener.listen(1)
    log(f"imu re-serve listening on {args.imu_listen}")

    imu_lock = threading.Lock()
    imu_client: socket.socket | None = None
    imu_backlog = bytearray()
    imu_dropped = 0

    def accept_imu_clients() -> None:
        nonlocal imu_client
        while True:
            client, _ = listener.accept()
            with imu_lock:
                if imu_client is not None:
                    client.close()  # one forwarder at a time
                    continue
                imu_client = client
                backlog = bytes(imu_backlog)  # replay what arrived before it dialed
                imu_backlog.clear()
            client.sendall(backlog)
            log("imu client connected (forwarder)")

    threading.Thread(target=accept_imu_clients, daemon=True).start()

    def forward_imu(record: bytes) -> None:
        nonlocal imu_client, imu_dropped
        with imu_lock:
            if imu_client is None:
                if len(imu_backlog) + len(record) <= IMU_CLIENT_QUEUE_MAX_BYTES:
                    imu_backlog.extend(record)
                else:
                    imu_dropped += 1
                    del imu_backlog[:len(record)]  # oldest out, newest in
                return
            try:
                imu_client.sendall(record)
            except OSError:
                log("imu client disconnected")
                imu_client.close()
                imu_client = None

    # ---- Command dispatch: a worker thread, so netplan apply (up to 60 s)
    # never blocks the IMU/serial reader ----
    command_queue: list[dict] = []
    command_cond = threading.Condition()

    def dispatch_loop() -> None:
        while True:
            with command_cond:
                while not command_queue:
                    command_cond.wait()
                payload = command_queue.pop(0)
            op = str(payload.get("op", ""))
            if op == "_dbg":
                # ESP32 security/pairing events relayed from the firmware —
                # diagnostic visibility into the SMP dance (docs/phone-control.md).
                log(f"esp32: {json.dumps(payload.get('ev', ''))} "
                    f"{json.dumps({k: v for k, v in payload.items() if k not in ('op', 'ev')})}")
                continue
            try:
                result, logline = state.dispatch(op, payload)
                log(f"cmd {op}: {logline}")
                send_status(result)
            except CommandError as error:
                log(f"cmd {op} rejected: {error}")
                send_status({"err": str(error)[:80]})
            except Exception as error:  # noqa: BLE001 — status must always serve
                log(f"cmd {op} internal error: {error}")
                send_status({"err": "internal error"})

    threading.Thread(target=dispatch_loop, daemon=True).start()

    def status_loop() -> None:
        while True:
            time.sleep(STATUS_PERIOD_S)
            send_status()

    threading.Thread(target=status_loop, daemon=True).start()

    # ---- CDC reader: split records from PCVEVT lines on exact boundaries ----
    selector = selectors.DefaultSelector()
    selector.register(serial_fd, selectors.EVENT_READ)

    buf = bytearray()
    synced = False

    def valid_record_at(offset: int) -> bool:
        kind = buf[offset]
        if kind not in IMU_KINDS:
            return False
        if offset + IMU_RECORD_BYTES > len(buf):
            return False
        for fo in (8, 12, 16):
            x, = struct.unpack_from("<f", buf, offset + fo)
            if x != x or x in (float("inf"), float("-inf")):
                return False
        return True

    while True:
        for _key, _mask in selector.select(timeout=0.5):
            chunk = os.read(serial_fd, 65536)
            if chunk:
                buf.extend(chunk)
        if not buf:
            continue

        progress = True
        while progress and buf:
            progress = False
            head = buf[0]
            if head in IMU_KINDS and len(buf) >= IMU_RECORD_BYTES:
                if not synced:
                    # Attach mid-stream: demand two consecutive structurally
                    # valid records before trusting the boundary (the same
                    # discipline as the forwarder's resync).
                    if len(buf) >= 2 * IMU_RECORD_BYTES and valid_record_at(0) \
                            and valid_record_at(IMU_RECORD_BYTES):
                        seq0 = buf[2] | (buf[3] << 8)
                        seq1 = buf[IMU_RECORD_BYTES + 2] | (buf[IMU_RECORD_BYTES + 3] << 8)
                        if ((seq0 + 1) & 0xFFFF) == seq1:
                            synced = True
                            log("imu stream synced")
                        else:
                            del buf[:1]
                            break
                    else:
                        del buf[:1]
                        break
                record = bytes(buf[:IMU_RECORD_BYTES])
                del buf[:IMU_RECORD_BYTES]
                forward_imu(record)
                progress = True
                continue
            if head == ord("P"):
                newline = buf.find(b"\n")
                if newline == -1:
                    if len(buf) > 1024:  # unterminated garbage: drop it
                        buf.clear()
                    break
                line = bytes(buf[:newline])
                del buf[:newline + 1]
                if line.startswith(LINE_PREFIX):
                    try:
                        payload = json.loads(line[len(LINE_PREFIX):].decode())
                        if not isinstance(payload, dict):
                            raise ValueError("not an object")
                    except (ValueError, UnicodeDecodeError):
                        log(f"bad command line: {line[:60]!r}")
                        send_status({"err": "malformed json"})
                        continue
                    with command_cond:
                        if len(command_queue) >= COMMAND_QUEUE_MAX:
                            log("command queue full — dropping")
                            send_status({"err": "busy"})
                        else:
                            command_queue.append(payload)
                            command_cond.notify()
                progress = True
                continue
            # Neither record nor line at this offset: unsynchronised.
            del buf[:1]
            synced = False


if __name__ == "__main__":
    main()
