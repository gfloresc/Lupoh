#!/usr/bin/env python3
"""Motor torque of the digital twin: fraction of samples above the actuator peak.

Usage: python3 motor_effort.py DATA.npz

The knee motor drives the tibia through a chain from the hip axis, so the motor
torques are tau_1, tau_2 - tau_3 and tau_3.
"""
import sys
import numpy as np

PEAK, LIMIT = 38.0, 50.0       # actuator peak and joint limit of the simulation [N m]
d, motor = np.load(sys.argv[1]), []
for leg in ("FL", "FR", "BL", "BR"):
    s = [d[f"{leg}_{j}_sim"] for j in "HFT"]
    tau = [np.interp(s[0][:, 0], x[:, 0], np.clip(x[:, 3], -LIMIT, LIMIT)) for x in s]
    motor.append(np.c_[tau[0], tau[1] - tau[2], tau[2]])
motor = np.abs(np.concatenate(motor))
print(f"samples above {PEAK:.0f} N m: {100 * (motor > PEAK).mean():.2f} %")
