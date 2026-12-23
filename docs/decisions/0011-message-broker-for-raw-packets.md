---
kind: decision
status: accepted
date: 2026-12-23T15:10:00-05:00
depends_on: [0010]
source: docs/issues/2026_12_23_data_dropped_when_behind.md
---

# 0011 — Raw packets go through a message broker: NATS JetStream

## Context

The server receives, records and maps in one process, so slow mapping competes with recording. Until 2026-12-23 it also
deleted scans when it was behind. 0010 turned a broker down as operational weight; the user wants one: mapping may fall
behind, data may not be lost.

## Options

- **Custom broker and client.** Ruled out by the user: reliability is the goal, and nobody wants to maintain one.
- **Iggy.** Last resort (user): would need much more testing.
- **Pulsar.** Ruled out by the user as too heavy for a Wyse 5070. Not measured.
- **Kafka.** Not measured. Also a JVM.
- **MQTT.** Light, but keeps no log that a new reader can read from the start.
- **NATS JetStream.** One binary, stores to disk, readers start anywhere, official Node client. Measured below.

## Measured on the 5070 (NATS 2.14.11, pinned to one core, `sync_interval: always`)

The default confirms a message before it is on the disk (written out every two minutes). `sync_interval: always` is required.

| Packets per message | In flight | Packets/s |
|---|---|---|
| 1 | 256 | 424 |
| 8 | 64 | 2,036 |
| 16 | 64 | 4,550 |
| 32 | 64 | 12,546 |

The rig sends about 1,850/s, IMU included. So the client has to collect packets into bigger messages (also the user's call).

`walk-2026-12-23-112457`, both lidars at real speed from the laptop, about 40 ms per message, one in flight per lidar, broker
killed with `kill -9` during the walk and started again after 8 s:

- 285,258 frames in 4,661 messages. Every reader got every frame once and in order, bytes equal to the recording.
- Two readers slowed down on purpose ended more than 4 minutes after the walk and missed nothing.
- Broker: 10 to 16 % of one core, 72 MB. Confirmation 9 ms median, about 250 ms p99.
- About 46 fsyncs per second while running, seen with strace.

After a failure the sender asks for its last stored message and goes on from there; every message states the one it follows,
so none is stored twice.

## Not tested

- ⬜ A power cut on the 5070. `kill -9` does not test that.
- ⬜ The 3040 as the sender, and Wi-Fi dropouts. It still needs a disk buffer for those, whatever the broker.
- ⬜ A full disk.

## Decision

NATS JetStream is the broker (user, 2026-12-23: the best lightweight solution). **Not installed and not built.** How the
pipeline around it looks is open: the user is having the whole project reviewed and a design document written first.

One possible shape, not decided: forwarder → JetStream (one core) → separate consumers: one writes `~/pcv-recordings/<walk>/<lidar>.raw`, one per map. Mapping
does not get faster by this. `src/lidar-mapper.ts` is the mapper without its input: it goes by the sensors' clocks only, so
that a live map and one made afterwards should be the same (⬜ not tested).
