# NimBLE 2.6 API signature drift silently disables callbacks — wrong-named overrides compile as brand-new virtuals that never run

**Date:** 2026-12-15  
**Component:** `firmware/bno085_streamer/bno085_streamer.ino` — `PcvServerCallbacks`, `setupBle()`  
**Severity:** High — every drifted signature produced a clean compile and a firmware that *looked* paired/connected while security and passkey handling silently never ran, costing multiple full flash/test/diagnose cycles.

---

## Observed symptom

The ESP32-S3 BLE bridge compiled and advertised, but during bring-up several
behaviors "mysteriously" never fired: the numeric-comparison confirmation never
auto-accepted (pairing timed out from the phone), authentication-complete
events never logged, and passkey events never appeared — with zero compiler
warnings or runtime errors to explain why.

---

## Root cause

### C++ virtuals drift between NimBLE versions, and an override with the wrong name/signature compiles as a *new* method

NimBLE-Arduino 2.x reworked the callback API relative to the widely-copied
1.x examples. Any override whose name or parameter list no longer matches the
base virtual does not fail to compile — it becomes an ordinary new method that
nothing ever calls, while the base class's default (often no-op) version
silently handles the event. The specific traps hit in
`bno085_streamer.ino`:

| Wrong (1.x habit / typo) | NimBLE 2.6 correct form | Silent effect |
|---|---|---|
| `setCallbacks(cb, true)` | `setCallbacks(cb)` — single argument | extra-arg call *does* fail to compile, but old snippets with the 2-arg form send you hunting the wrong error |
| `onConfirmPasskey(NimBLEConnInfo&, uint32_t)` misspelled / old name `onPassKeyConfirm` | `onConfirmPassKey(NimBLEConnInfo& connInfo, uint32_t passkey)` — capital **K** | pair confirmation never auto-accepts |
| `onAuthenticationComplete(NimBLEConnInfo&, int reason)` | `onAuthenticationComplete(NimBLEConnInfo& connInfo)` — no reason param | does not override; auth-complete never observed |
| `onConnect(NimBLEServer*, NimBLEConnInfo*)` (pointer) | `onConnect(NimBLEServer* server, NimBLEConnInfo& connInfo)` — reference | connect-side `startSecurity` never runs |
| `NIMBLE_CHAR::...` | `NIMBLE_PROPERTY::READ / WRITE / NOTIFY` | does not compile, but the constant namespace rename costs a cycle each time it's forgotten |

### Arduino `.ino` auto-prototype injection hoists generated prototypes above the sketch's first function

The IDE prepends auto-generated function prototypes near the top of the
translation unit — *above* user code. A type that is only defined later (e.g.
the `GyroSource` enum used by `applyGyroSource`) therefore appears in the
injected prototype before its definition, producing baffling
"`GyroSource` does not name a type" errors far from the real site. Any
enum/struct used in a function signature must be declared before the first
function definition (`enum GyroSource` now precedes `setupBle()` and the
helper functions).

---

## Troubleshooting steps taken

1. **Suspected pairing/SSP logic first** — spent cycles at the SMP layer
   (IO capabilities, key distribution) before realizing the relevant
   callbacks were never invoked at all; the `_dbg` relay showed *no* events
   for connect/auth/confirm even while the phone visibly paired.

2. **Diffed callback signatures against the installed NimBLE headers** — the
   board package's `NimBLEServer.h` / `NimBLEServerCallbacks.h` under
   `~/.arduino15` is the only source of truth; each mismatched override was
   found there (`onConfirmPassKey`, reference-typed `NimBLEConnInfo&`, the
   removed reason parameter).

3. **Adopted a verify-every-callback discipline** — after each fix, exercised
   the event and confirmed it arrived via the `_dbg` CDC relay in the daemon
   journal rather than trusting the compile.

---

## Fix

### `firmware/bno085_streamer/bno085_streamer.ino` — match NimBLE 2.6 virtual signatures exactly, and declare types before any function

Callbacks now mirror the 2.6 headers: `onConfirmPassKey(NimBLEConnInfo&,
uint32_t)` auto-accepts via `NimBLEDevice::injectConfirmPasskey(connInfo,
true)`, `onAuthenticationComplete(NimBLEConnInfo&)` relays the auth event,
`onConnect(NimBLEServer*, NimBLEConnInfo&)` forces the security procedure,
and `GyroSource` is declared before the functions that use it so the injected
prototypes resolve. `NIMBLE_PROPERTY::*` is used for characteristic flags.

The general rule going forward: when a NimBLE callback "doesn't fire", diff
the override against the installed header before debugging protocol logic —
a clean compile proves nothing about virtual dispatch.

---

## Files changed

- `firmware/bno085_streamer/bno085_streamer.ino` — `PcvServerCallbacks`
  (`onConnect`, `onDisconnect`, `onConfirmPassKey`, `onAuthenticationComplete`),
  `setupBle()` (single-arg `setCallbacks`, `NIMBLE_PROPERTY::*`), `GyroSource`
  enum placement
