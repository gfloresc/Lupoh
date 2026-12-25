#!/usr/bin/env python3
"""Check that equal segments give the highest payload for each total leg length and hip height (S = 15 cm)."""
import numpy as np, design_space as d
n = bad = 0
for tot in np.arange(.34, .461, .01):
    for h in np.arange(.18, .45, .01):
        v = [d.payload(a, tot - a, h) for a in np.arange(max(.16, tot - .24), min(.24, tot - .16) + 1e-9, .005)]
        v = [p for p in v if p == p and p >= 0]; e = d.payload(tot / 2, tot / 2, h)
        if v and e == e: n += 1; bad += max(v) > e + .01
print('cases', n, 'where unequal segments do better', bad)
