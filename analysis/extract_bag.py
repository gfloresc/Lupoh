#!/usr/bin/env python3
"""Read a Lupoh ROS 1 recording and store the signals used by the other scripts.

Usage: python3 extract_bag.py RECORDING.bag OUTPUT.npz

<LEG>_hw       time, position of joints q1, q2, q3 measured by the motors [rad]
<LEG>_<J>_sim  time, position reference, position, effort of the simulated joint
<LEG>_<J>_cmd  time, position reference published by the controller
imu            time, measured torso roll and pitch [rad]
rtf            time, real-time factor of the simulation

Legs: FL, FR, BL, BR. Joints: H (abduction), F (hip), T (knee).
Times follow the clock of the recording, which is the simulation clock.
"""
import sys
import numpy as np
from rosbags.rosbag1 import Reader
from rosbags.typesys import Stores, get_typestore, get_types_from_msg

CAN_TOPIC = {"FL": "FI", "FR": "FD", "BL": "BI", "BR": "BD"}
P_MAX = 12.5       # position range of the AK10-9 CAN message [rad]

topics = {f"/lecturaCAN_{c}": f"{leg}_hw" for leg, c in CAN_TOPIC.items()}
for leg in CAN_TOPIC:
    for j in "HFT":
        topics[f"/lupoh_controller/{leg}_{j}/state"] = f"{leg}_{j}_sim"
        topics[f"/lupoh_controller/{leg}_{j}/command"] = f"{leg}_{j}_cmd"
topics["/angulo_lupoh_real"] = "imu"
topics["/gazebo/performance_metrics"] = "rtf"


def positions(values):
    """Joint positions from the CAN replies of one leg (7 bytes per motor), or None if incomplete."""
    b = [int(v) & 0xFF for v in values]
    if len(b) < 20 or 0 in (b[0], b[7], b[14]):
        return None
    return [((b[k + 1] << 8) | b[k + 2]) / 65535 * 2 * P_MAX - P_MAX for k in (0, 7, 14)]


def main(bag, out):
    ts = get_typestore(Stores.ROS1_NOETIC)
    data = {}
    with Reader(bag) as reader:
        cons = [c for c in reader.connections if c.topic in topics]
        for c in cons:
            definition = getattr(c.msgdef, "data", c.msgdef)
            try:
                ts.register(get_types_from_msg(definition, c.msgtype))
            except Exception:      # already known type
                pass
        for c, stamp, raw in reader.messages(connections=cons):
            m, key, t = ts.deserialize_ros1(raw, c.msgtype), topics[c.topic], stamp / 1e9
            if key.endswith("_hw"):
                q = positions(m.data)
                if q is None:
                    continue
                row = (t, *q)
            elif key.endswith("_sim"):
                row = (t, m.set_point, m.process_value, m.command)
            elif key.endswith("_cmd"):
                row = (t, m.data)
            elif key == "imu":
                row = (t, m.x, m.y)
            else:
                row = (t, m.real_time_factor)
            data.setdefault(key, []).append(row)
    np.savez_compressed(out, **{k: np.array(v) for k, v in data.items()})


if __name__ == "__main__":
    main(*sys.argv[1:3])
