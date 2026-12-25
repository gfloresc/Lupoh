#!/usr/bin/env python3
"""Joint position differences between the robot and its digital twin (Table 3).

Usage: python3 twin_error.py DATA.npz [SHIFT_MS]

DATA.npz comes from extract_bag.py. The hardware signal is advanced by SHIFT_MS (default 76).
Only the periods within 0.5 s of commanded joint motion are used.
"""
import sys
import numpy as np

LEGS, JOINTS, DT = ("FL", "FR", "BL", "BR"), "HFT", 0.004


def main(path, shift=0.076):
    d = np.load(path)
    r = d["rtf"]           # the recording uses the simulation clock: convert it to wall time
    wall = np.r_[0, np.cumsum(np.diff(r[:, 0]) / np.clip(r[1:, 1], .05, 2))]
    sig = {k: np.c_[np.interp(d[k][:, 0], r[:, 0], wall), d[k][:, 1:]]
           for k in d.files if k.endswith(("_hw", "_sim", "_cmd"))}
    g = np.arange(max(s[0, 0] for s in sig.values()) + .5, min(s[-1, 0] for s in sig.values()) - .5, DT)
    moving, pairs = np.zeros(len(g), bool), {}
    for leg in LEGS:
        for j, name in enumerate(JOINTS):
            ref = np.interp(g, *sig[f"{leg}_{name}_cmd"].T)
            fast = np.abs(np.gradient(ref, DT)) > .05
            moving |= np.convolve(fast, np.ones(int(1 / DT)), "same") > 0
            hw, s = sig[f"{leg}_hw"], sig[f"{leg}_{name}_sim"]
            twin = np.interp(g, s[:, 0], s[:, 2])
            sign = 1 if np.corrcoef(np.interp(g, hw[:, 0], hw[:, 1 + j]), twin)[0, 1] > 0 else -1
            pairs[leg, name] = hw[:, 0], sign * hw[:, 1 + j], twin

    def error(name, dt):
        return np.concatenate([(np.interp(g + dt, pairs[l, name][0], pairs[l, name][1]) - pairs[l, name][2])[moving]
                               for l in LEGS])

    def rms(e):
        return np.sqrt(np.mean(e**2))

    print(f"commanded motion: {moving.sum() * DT:.0f} s of {g[-1] - g[0]:.0f} s")
    for label, dt in (("no shift", 0), (f"{1000 * shift:.0f} ms", shift)):
        print(label, *(f"q{i + 1}: rms {rms(e):.3f}, p95 {np.quantile(np.abs(e), .95):.3f}"
                       for i, e in enumerate(error(n, dt) for n in JOINTS)), sep="  ")
    shifts = np.arange(0, .16, .004)
    best = shifts[np.argmin([np.mean([rms(error(n, k)) for n in JOINTS]) for k in shifts])]
    print(f"shift that minimizes the mean rms difference: {1000 * best:.0f} ms")


if __name__ == "__main__":
    main(sys.argv[1], *(float(a) / 1000 for a in sys.argv[2:3]))
