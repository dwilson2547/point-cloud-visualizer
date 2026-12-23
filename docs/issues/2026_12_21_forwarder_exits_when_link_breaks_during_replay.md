# The forwarder exits when the link breaks while it resends

**Date:** 2026-12-21
**Component:** `src/forwarder-spool.ts` (`replayOldest`; replaced 2026-12-23 by `src/forwarder-outbox.ts`), `src/vlp16-forwarder.ts`
**Severity:** High. That lidar's recording ends for the rest of the walk.
**Status:** Fixed, on the Wyse 3040 since 2026-12-21. Not tried on a real walk yet.

## Observed symptom

Found with a test, not on a walk. After an outage the forwarder resends what it kept on its SSD. When the
connection was cut a second time during that, the process ended with exit code 1:

```
server connection lost — buffering under .../spool, reconnecting in 1s
spool: replay interrupted (WebSocket is not open: readyState 3 (CLOSED))
Error: WebSocket is not open: readyState 3 (CLOSED)
```

`edge/pcv-edge-ctl/pcv-capture.sh` does not start a forwarder again: it waits until both are gone.

## Root cause

Every resent frame gets a promise from `ws.send`, and only the last one of a burst is awaited. When the
connection closes, all of them reject. The one that is awaited reaches the `catch` that handles this case; the
others are unhandled rejections, which end a Node process.

## Fix

Those promises get an empty `catch`. The awaited one still reports the failure, and the forwarder reconnects
and sends the segment again. The same in the loop that sends the live frames held back during a replay.

## Validation

`test/record-only-replay.test.ts` runs the real forwarder over a slow link that breaks after 1.9 of 3 MB: all
2,500 packets are in the recording. The version before this, with a normal server and packets from
`walk-2026-12-20-221715`, exits with code 1 in the same test.
The fixed version also passes it on the Wyse 3040 itself.

## Still open

A segment that is sent again puts up to 16 MB of packets into the recording twice. More than 5 s of them look
like a lidar restart to `join-walk` and to the live join, which then refuse that walk. The recording itself is
complete. In `TODO.md`.
