#!/usr/bin/env python3
"""Torso leveling errors on the tilting platform.

Usage: python3 leveling.py DATA.npz [START_S DURATION_S]

The defaults select the 50-s window reported in the article.
"""
import sys
import numpy as np

start, length = (float(a) for a in sys.argv[2:4]) if len(sys.argv) > 3 else (269.0, 50.0)
a = np.load(sys.argv[1])["imu"]
t = a[:, 0] - a[0, 0] - start
a = a[(t >= 0) & (t <= length)]
for name, x in (("roll", a[:, 1]), ("pitch", a[:, 2])):
    print(f"{name}: rms {np.sqrt(np.mean(x**2)):.3f}, mean abs. {np.mean(np.abs(x)):.3f}, max. {np.abs(x).max():.3f} rad")
