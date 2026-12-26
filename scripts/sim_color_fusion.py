#!/usr/bin/env python3
"""Synthetic comparison of per-voxel colour estimators (docs/voxel-color-fusion.md).

Each simulated voxel has one true colour and is observed in K frames. Every observation has
a range and a view angle, which set its noise. Two weightings are compared: sampling density
(cos(theta) / d^2) and inverse variance (1 / sigma^2). A fraction of observations is
contaminated: it carries the colour of a per-voxel occluder instead (occlusion bleed that got
past the visibility test).

The first three tables present observations in random order. The "walk order" tables present the
same kind of samples the way a walk does, in runs: a few close wrong-coloured samples and many
far true ones, in both orders. That is where the streaming estimators differ.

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


def two_slot_erosion(obs, w):
    """two_slot, but a sample that fits neither slot wears the lighter slot down by its weight
    instead of being dropped, so a run of light samples can displace one heavy early sample."""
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
                s[best] *= (sw[best] - wi) / sw[best]
                sw[best] -= wi
                continue
            wi = wi - sw[best]
            s[best], sw[best] = 0.0, 0.0
            if wi <= 0:
                continue
        s[best] += x * wi
        sw[best] += wi
    k = int(np.argmax(sw))
    return s[k] / sw[k]


RESERVOIR_N = 32


def reservoir_cluster_mean(obs, w):
    """Keep RESERVOIR_N samples chosen without regard to weight or arrival order (here a seeded
    permutation; in the stage, the smallest hashes of (voxel, frame)). Then take the weighted
    medoid of the kept samples and return the weighted mean of those within SLOT_DIST of it."""
    rng = np.random.default_rng(len(w) * 7919 + int(obs[:, 0].sum() * 1e6))
    keep = rng.permutation(len(w))[:RESERVOIR_N]
    o, ww = obs[keep], w[keep]
    dist = np.linalg.norm(o[:, None, :] - o[None, :, :], axis=2)
    near = dist[int(np.argmin(dist @ ww))] < SLOT_DIST
    return (o[near] * ww[near, None]).sum(0) / ww[near].sum()


# Each estimator gets the observations in arrival order, the density weights cos(theta) / d^2
# and the inverse-variance weights 1 / sigma^2 (about 19:1 here; 1/sigma is about 4.4:1) (the noise is known here; on a real camera it
# would have to be modelled).
ESTIMATORS = {
    "last seen": lambda o, w, v: o[-1],
    "best single (max density weight)": lambda o, w, v: o[np.argmax(w)],
    "mean, equal weights": lambda o, w, v: o.mean(0),
    "mean, density weights": lambda o, w, v: weighted_mean(o, w),
    "mean, inverse-variance weights": lambda o, w, v: weighted_mean(o, v),
    "two-slot, density weights": lambda o, w, v: two_slot(o, w),
    "two-slot, inverse-variance weights": lambda o, w, v: two_slot(o, v),
    "two-slot + erosion, inverse-variance weights": lambda o, w, v: two_slot_erosion(o, v),
    "two-slot + erosion, 1/sigma weights": lambda o, w, v: two_slot_erosion(o, np.sqrt(v)),
    f"reservoir-{RESERVOIR_N} cluster mean, inverse-variance": lambda o, w, v: reservoir_cluster_mean(o, v),
    f"reservoir-{RESERVOIR_N} cluster mean, 1/sigma weights": lambda o, w, v: reservoir_cluster_mean(o, np.sqrt(v)),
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


def run_ordered(voxels, n_wrong_each, n_true, reverse, rng):
    """Walk-ordered arrival: n_wrong_each close, face-on samples of each of two wrong colours
    come first, then n_true far, oblique samples of the true colour (or the reverse order)."""
    err = {name: np.empty(voxels) for name in ESTIMATORS}
    nb = 2 * n_wrong_each
    for i in range(voxels):
        truth, o1, o2 = rng.random(3), rng.random(3), rng.random(3)
        base = np.array([o1] * n_wrong_each + [o2] * n_wrong_each + [truth] * n_true)
        d = np.concatenate([rng.uniform(0.5, 1.5, nb), rng.uniform(4.0, 8.0, n_true)])
        cos_t = np.concatenate([rng.uniform(0.8, 1.0, nb), rng.uniform(0.2, 0.6, n_true)])
        sigma = 0.02 + 0.03 * d / 8.0 + 0.05 * (1.0 - cos_t)
        obs = np.clip(base + rng.normal(0.0, 1.0, base.shape) * sigma[:, None], 0.0, 1.0)
        w, v = cos_t / d**2, 1.0 / sigma**2
        if reverse:
            obs, w, v = obs[::-1], w[::-1], v[::-1]
        for name, fn in ESTIMATORS.items():
            err[name][i] = np.linalg.norm(fn(obs, w, v) - truth)
    return err


def show(title, err):
    print(f"\n{title}")
    print(f"{'estimator':48s} {'median':>8s} {'p95':>8s} {'> 0.10':>8s}")
    for name, e in err.items():
        print(f"{name:48s} {np.median(e):8.4f} {np.percentile(e, 95):8.4f} {np.mean(e > 0.10):8.1%}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--voxels", type=int, default=20000)
    ap.add_argument("--seed", type=int, default=1)
    args = ap.parse_args()
    for contamination in (0.0, 0.05, 0.20):
        rng = np.random.default_rng(args.seed)
        err = run(args.voxels, contamination, rng)
        show(f"random order, contaminated observations: {contamination:.0%}   (error = distance in linear RGB, 0..1.73)", err)
    ordered_voxels = max(1, args.voxels // 5)
    for n_wrong, reverse in ((1, False), (1, True), (3, False), (3, True)):
        rng = np.random.default_rng(args.seed)
        err = run_ordered(ordered_voxels, n_wrong, 30, reverse, rng)
        order = "true colour first, wrong last" if reverse else "wrong first, true colour last"
        show(f"walk order, {n_wrong}+{n_wrong} close wrong samples and 30 far true ones: {order}", err)


if __name__ == "__main__":
    main()
