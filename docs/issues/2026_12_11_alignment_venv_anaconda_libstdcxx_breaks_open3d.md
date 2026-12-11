# An alignment venv built from an Anaconda interpreter cannot import Open3D: its RPATH drags in an ancient bundled libstdc++ missing GLIBCXX_3.4.30

**Date:** 2026-12-11  
**Component:** `alignment/setup.sh` — venv interpreter selection (host toolchain interaction, not repo logic)  
**Severity:** Medium — the sidecar is unrunnable on any host where `python3` resolves to an Anaconda interpreter until the venv is rebuilt; the failure surfaces as an `ImportError` deep inside Open3D with a path pointing at a *different* Python's library directory, which is misleading.

---

## Observed symptom

`alignment/run.sh --session-id vlp16-walk-house-001` exited 1 immediately with:

```
ImportError: /home/daniel/anaconda3/envs/py39/bin/../lib/libstdc++.so.6:
version `GLIBCXX_3.4.30' not found
(required by .../alignment/.venv/lib/python3.13/site-packages/open3d/libOpen3D.so.0.20)
```

Two facts that did not add up: the venv was `python3.13`, but the failing library came from an
Anaconda env named `py39`; and `LD_LIBRARY_PATH` was empty, so no obvious environment poisoning.

---

## Root cause

### `alignment/.venv/bin/python` symlinked to the Anaconda base interpreter, whose RPATH captures library resolution

`setup.sh` runs `python3 -m venv`, and on this host `python3` resolves to
`/home/daniel/anaconda3/envs/py39/bin/python3.13` (the env name refers to the environment's
original purpose, not its current contents). A venv's `bin/python` is a symlink to the base
interpreter, so the process is Anaconda's Python binary with
`RPATH = $ORIGIN/../lib` — i.e. `~/anaconda3/envs/py39/lib`. That directory holds a `libstdc++.so.6`
from the GCC era the env was built with, which predates `GLIBCXX_3.4.30`; the dynamic loader
prefers RPATH results over the system library, and Open3D 0.20 (built against a modern toolchain)
fails to load. No environment variable was involved — which is why unsetting `LD_LIBRARY_PATH`
changed nothing.

---

## Troubleshooting steps taken

1. **Ruled out `LD_LIBRARY_PATH` poisoning** — the variable was empty; `env -u LD_LIBRARY_PATH` reproduced the identical error.
2. **Followed the failing path back to its owner** — `readlink -f alignment/.venv/bin/python` resolved to the Anaconda interpreter; `readelf -d` on that binary showed `RPATH: [$ORIGIN/../lib]`, pinning the mechanism.
3. **Confirmed the system toolchain is new enough** — `strings /usr/lib/x86_64-linux-gnu/libstdc++.so.6` contains `GLIBCXX_3.4.30`, so the system runtime satisfies Open3D.
4. **Proved the diagnosis** — `LD_PRELOAD=/usr/lib/x86_64-linux-gnu/libstdc++.so.6` let the broken venv import Open3D, confirming the only problem was library resolution order.
5. **Rebuilt with a distro interpreter** — `PYTHON=/usr/bin/python3 alignment/setup.sh` (the script already honours `PYTHON`); the new venv imports Open3D cleanly with no preloads.

---

## Fix

Rebuild the sidecar venv from a distribution interpreter on hosts where Anaconda shadows the
system `python3`:

```bash
rm -rf alignment/.venv
PYTHON=/usr/bin/python3 bash alignment/setup.sh
```

`setup.sh` needed no change — `PYTHON` was already honoured; the venv had simply been created
from the wrong interpreter. No repo files changed for this issue.

---

## Files changed

- None (host environment; `alignment/.venv` rebuilt from `/usr/bin/python3`)
