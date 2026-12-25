# Analysis scripts

```bash
pip install numpy matplotlib rosbags
```

| Script | Purpose |
|---|---|
| `design_space.py [figure.pdf]` | Quasi-static model: required motor torque, operating bands, payload, stride, tip-over angles, and figure |
| `equal_split.py` | Compares equal and unequal segments for each total leg length and hip height |
| `extract_bag.py recording.bag data.npz` | Extracts joint and torso signals from a ROS 1 recording |
| `twin_error.py data.npz [shift_ms]` | Joint position differences between the robot and the digital twin |
| `motor_effort.py data.npz` | Motor torque of the digital twin compared with the actuator peak |
| `leveling.py data.npz [start_s duration_s]` | Torso leveling errors on the tilting platform |

The first two scripts need no data. The others use recordings of the robot, which are not stored in this repository because of their size.
