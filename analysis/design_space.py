#!/usr/bin/env python3
"""Quasi-static design space of Lupoh: operating bands, payload, stride, tip-over angles, and figure.

Usage: python3 design_space.py [output.pdf]
"""
import sys
from decimal import Decimal, ROUND_HALF_UP
import numpy as np

M = 19.25          # robot mass [kg]
TAU_MAX = 38.0     # peak actuator torque [N m]
ETA = 0.5          # fraction of peak torque for static support
G0 = 9.81          # gravity [m/s^2]
STRIDE = 0.15      # stride S [m]
L1 = 0.0824        # lateral offset, abduction axis to leg plane [m] (CAD)
DX = 0.174         # hip half-separation, longitudinal [m] (CAD)
DY = 0.088         # hip half-separation, lateral [m] (CAD)
EXT_MAX = 0.97     # maximum leg extension / (L2 + L3)
KNEE_MIN = 0.03    # minimum knee height [m]
X = np.linspace(-STRIDE / 2, STRIDE / 2, 301)


def knee(L2, L3, h, x):
    """Knee position (forward, down) relative to the hip."""
    r = np.hypot(x, h)
    a = np.arccos(np.clip((L2**2 + r**2 - L3**2) / (2 * L2 * r), -1, 1))
    th = np.arctan2(x, h) + a
    return L2 * np.sin(th), L2 * np.cos(th)


def payload(L2, L3, h, l1=L1):
    """Torque-limited payload [kg], or nan if the geometry is inadmissible."""
    r = np.hypot(X, h)
    if r.max() > EXT_MAX * (L2 + L3) + 1e-9 or r.min() < abs(L2 - L3):
        return np.nan
    kx, kz = knee(L2, L3, h, X)
    if (h - kz).min() < KNEE_MIN - 1e-9:
        return np.nan
    g = max(l1, np.abs(kx).max(), np.abs(X - kx).max())
    return 2 * ETA * TAU_MAX / (G0 * g) - M


def stride_max(L2, L3, h):
    d = (EXT_MAX * (L2 + L3))**2 - h**2
    return 2 * np.sqrt(d) if d > 0 else np.nan


def rnd(v, n=1):
    q = Decimal(1).scaleb(-n)
    return "--" if np.isnan(v) else str(Decimal(repr(round(float(v), 6))).quantize(q, ROUND_HALF_UP))


def pay_txt(v):
    return "--" if np.isnan(v) or v < 0 else rnd(v)


CONFIGS = [(160, 160), (200, 200), (240, 240), (160, 240), (240, 160), (177, 175)]


def table():
    print(f"Abduction bound on payload: {rnd(2*ETA*TAU_MAX/(G0*L1)-M)} kg")
    for a, b in CONFIGS:
        p, q = a / 1000, b / 1000
        hs = np.arange(200, 1000) / 2000
        band = [h for h in hs if payload(p, q, h) >= 0]
        lo, hi = band[0], band[-1]
        tip = [rnd(np.degrees(np.arctan((DY + L1) / h))) for h in (lo, hi)]
        print(a, b, f"{rnd(100*lo)}--{rnd(100*hi)}",
              *[pay_txt(payload(p, q, h)) for h in (.25, .32, .40)],
              rnd(100 * stride_max(p, q, .30)), *tip)
    for name, d in (("lateral", DY + L1), ("longitudinal", DX)):
        print("tip-over", name, "h=32 cm, +/-10 mm:",
              [rnd(np.degrees(np.arctan((d + e) / .32))) for e in (-.01, .01)])
    for L, h in ((.2, .32), (.24, .40)):
        k = max(knee(L, L, h, x)[0] for x in (-STRIDE / 2, STRIDE / 2))
        print(f"knee axes, L2=L3={L}, h={h}: inward {2000*(DX-k):.0f} mm, outward {2000*(DX+k):.0f} mm")


def figure(out):
    import matplotlib
    matplotlib.use("pdf")
    import matplotlib.pyplot as plt
    plt.rcParams.update({
        "text.usetex": True, "font.family": "serif", "font.serif": ["Times"],
        "font.size": 8, "axes.titlesize": 8, "axes.labelsize": 8,
        "xtick.labelsize": 7.5, "ytick.labelsize": 7.5, "axes.linewidth": 1.0,
        "xtick.direction": "in", "ytick.direction": "in",
        "xtick.top": True, "ytick.right": True})
    fig, ax = plt.subplots(1, 3, figsize=(5.92, 1.95), gridspec_kw={"width_ratios": [1.35, 1, 1]})
    sty = {(160, 160): ("b", "-."), (200, 200): ("k", "-"), (240, 240): ("r", "--"),
           (160, 240): ("0.45", ":"), (240, 160): ("#1b6b4a", (0, (3, 1, 1, 1, 1, 1)))}
    a = ax[0]
    hs = np.arange(240, 1000) / 2000
    for (p, q), (c, ls) in sty.items():
        a.plot(100 * hs, [payload(p / 1000, q / 1000, h) for h in hs], color=c, ls=ls, lw=1.3,
               label=f"$({p},{q})$")
    a.axhline(0, color="k", lw=0.9)
    a.grid(color="0.8", lw=0.4)
    a.set(xlim=(12, 47), ylim=(-6, 45), xlabel="Hip height $h$ [cm]", ylabel="Payload $m_p$ [kg]",
          title="(a) Payload envelope", yticks=range(0, 41, 10))
    a.legend(ncol=2, fontsize=6, loc="upper left", fancybox=False, edgecolor="k", framealpha=1,
             handlelength=2.6, columnspacing=0.8, borderpad=0.3, labelspacing=0.25)
    g = np.linspace(.16, .24, 161)
    P = np.array([[payload(p, q, .25) for p in g] for q in g])
    W = np.array([[100 * s if (s := stride_max(p, q, .35)) == s else np.nan for p in g] for q in g])
    for b, Z, fill, lines, t in ((ax[1], P, np.arange(-6, 27, 2), [0, 5, 10], "(b) Payload [kg], $h=25$ cm"),
                                 (ax[2], W, np.arange(0, 66, 5), [20, 30, 40, 50], "(c) Stride [cm], $h=35$ cm")):
        b.set_facecolor("0.85")
        cm = "Blues_r" if b is ax[1] else "Blues"
        b.contourf(1000 * g, 1000 * g, Z, fill, cmap=cm)
        cs = b.contour(1000 * g, 1000 * g, Z, lines, colors="k", linewidths=0.9, linestyles="-")
        b.clabel(cs, fontsize=6.5, fmt="%g")
        b.plot(200, 200, "ks", ms=4)
        b.set(xticks=(160, 200, 240), yticks=(160, 200, 240), title=t,
              xlabel="Femur $L_2$ [mm]", ylabel="Tibia $L_3$ [mm]")
    fig.tight_layout(pad=0.2, w_pad=0.9)
    fig.savefig(out)


def torque_table():
    """Maximum motor torque required without payload, and operating bands for three torque fractions."""
    global ETA
    eta0 = ETA
    print("L2 L3 | required torque [N m] at h = 25, 32, 40 cm | band [cm] for eta = 0.4, 0.5, 0.6")
    for p, q in ((160, 160), (200, 200), (220, 220), (240, 240), (177, 175)):
        t = [M * ETA * TAU_MAX / (payload(p / 1000, q / 1000, h) + M) for h in (.25, .32, .40)]
        bands = []
        for ETA in (.4, .5, .6):
            hs = [h / 2000 for h in range(200, 1000) if payload(p / 1000, q / 1000, h / 2000) >= 0]
            bands.append(f"{rnd(100 * hs[0])}--{rnd(100 * hs[-1])}")
        ETA = eta0
        print(p, q, "|", *("--" if x != x else rnd(x) for x in t), "|", *bands)


if __name__ == "__main__":
    table()
    torque_table()
    if len(sys.argv) > 1:
        figure(sys.argv[1])
