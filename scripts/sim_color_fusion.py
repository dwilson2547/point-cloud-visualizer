#!/usr/bin/env python3
"""Synthetic comparison of per-voxel colour estimators (docs/voxel-color-fusion.md).

Each simulated voxel has one true colour and is observed in K frames. Every observation has
a range and a view angle, which set its noise. Two weightings are compared: sampling density
(cos(theta) / d^2) and inverse variance (1 / sigma^2). A fraction of observations is
contaminated: it carries the colour of a per-voxel occluder instead (occlusion bleed that got
past the visibility test).

This measures the estimators against an invented noise model. It says nothing about a real
camera, calibration error or exposure drift.

Needs numpy; the alignment venv has it:

    alignment/.venv/bin/python scripts/sim_color_fusion.py [--voxels 20000] [--seed 1]
"""
import argparse

import numpy as np

SLOT_DIST = 0.15  # two-slot: a sample joins a slot when within this distance (linear RGB)


def weighted_mean(obs, w):
    return (obs * w[:, None]).sum(0) / w.sum()


def weighted_median(obs, w):
    out = np.empty(3)
    for c in range(3):
        order = np.argsort(obs[:, c])
        cum = np.cumsum(w[order])
        out[c] = obs[order[np.searchsorted(cum, cum[-1] / 2)], c]
    return out


def two_slot(obs, w):
    """Streaming: two (sum, weight) slots, 8 numbers of state, one pass in arrival order."""
    s = np.zeros((2, 3))
    sw = np.zeros(2)
    for x, wi in zip(obs, w):
        best, best_d = -1, SLOT_DIST
        for k in range(2):
            if sw[k] > 0:
                d = np.linalg.norm(x - s[k] / sw[k])
                if d < best_d:
                    best, best_d = k, d
        if best < 0:
            best = int(np.argmin(sw))
            if sw[best] > wi:
                # Both slots are occupied by something heavier and this sample fits neither.
                continue
            s[best], sw[best] = 0.0, 0.0
        s[best] += x * wi
        sw[best] += wi
    k = int(np.argmax(sw))
    return s[k] / sw[k]


# Each estimator gets the observations in arrival order, the density weights cos(theta) / d^2
# and the inverse-variance weights 1 / sigma^2 (the noise is known here; on a real camera it
# would have to be modelled).
ESTIMATORS = {
    "last seen": lambda o, w, v: o[-1],
    "best single (max density weight)": lambda o, w, v: o[np.argmax(w)],
    "mean, equal weights": lambda o, w, v: o.mean(0),
    "mean, density weights": lambda o, w, v: weighted_mean(o, w),
    "mean, inverse-variance weights": lambda o, w, v: weighted_mean(o, v),
    "two-slot, density weights": lambda o, w, v: two_slot(o, w),
    "two-slot, inverse-variance weights": lambda o, w, v: two_slot(o, v),
    "median, inverse-variance (keeps all samples)": lambda o, w, v: weighted_median(o, v),
}


def run(voxels, contamination, rng):
    err = {name: np.empty(voxels) for name in ESTIMATORS}
    for i in range(voxels):
        truth = rng.random(3)
        occluder = rng.random(3)
        k = rng.integers(5, 61)
        d = rng.uniform(0.5, 8.0, k)
        cos_t = rng.uniform(0.1, 1.0, k)
        sigma = 0.02 + 0.03 * d / 8.0 + 0.05 * (1.0 - cos_t)
        bad = rng.random(k) < contamination
        base = np.where(bad[:, None], occluder, truth)
        obs = np.clip(base + rng.normal(0.0, 1.0, (k, 3)) * sigma[:, None], 0.0, 1.0)
        w = cos_t / d**2
        for name, fn in ESTIMATORS.items():
            err[name][i] = np.linalg.norm(fn(obs, w, 1.0 / sigma**2) - truth)
    return err


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--voxels", type=int, default=20000)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    for contamination in (0.0, 0.05, 0.20):
        rng = np.random.default_rng(args.seed)
        err = run(args.voxels, contamination, rng)
        print(f"\ncontaminated observations: {contamination:.0%}   (error = distance in linear RGB, 0..1.73)")
        print(f"{'estimator':46s} {'median':>8s} {'p95':>8s} {'> 0.10':>8s}")
        for name, e in err.items():
            print(f"{name:46s} {np.median(e):8.4f} {np.percentile(e, 95):8.4f} {np.mean(e > 0.10):8.1%}")


if __name__ == "__main__":
    main()
