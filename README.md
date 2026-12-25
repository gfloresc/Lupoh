<h1 align="center">Lupoh</h1>

<p align="center"><b>An open-source quadruped robot with reconfigurable morphology and a digital twin</b></p>

<p align="center">
Hugo A. Moreno<sup>1</sup> · Luis A. Moreno<sup>1</sup> · Gerardo Flores<sup>2</sup><br>
<sup>1</sup> LAPyR, Center for Research in Optics, León, Mexico<br>
<sup>2</sup> RAPTOR Lab, Texas A&amp;M International University, Laredo, TX, USA
</p>

<p align="center">
<img alt="ROS Noetic" src="https://img.shields.io/badge/ROS-Noetic-22314E">
<img alt="Gazebo 11" src="https://img.shields.io/badge/Gazebo-11-blue">
<a href="LICENSE"><img alt="License: MIT" src="https://img.shields.io/badge/License-MIT-green"></a>
</p>

![Lupoh prototype, digital twin, knee arrangements, and predicted operating bands](docs/media/overview.png)

*Lupoh* is a quadruped robot with twelve actuated joints. Its femur and tibia lengths, torso dimensions, and knee orientation can be adjusted by hand, so that morphology can be treated as an experimental variable. A ROS/Gazebo digital twin shares the control software and leg geometry of the physical robot.

| Trot on hardware | Torso leveling | Digital twin |
|:---:|:---:|:---:|
| ![Trot on hardware](docs/media/trot.gif) | ![Torso leveling on a tilting platform](docs/media/leveling.gif) | ![Slope and pillars in Gazebo](docs/media/digital_twin.gif) |
| Real time | Playback ×2 | Playback ×2 |

## Video

<p align="center"><a href="https://youtu.be/ooReBjpYgUc"><img src="docs/media/video_cover.jpg" width="720" alt="Watch the supplementary video on YouTube"></a></p>

<p align="center"><a href="https://youtu.be/ooReBjpYgUc">Watch the supplementary video on YouTube</a> (2:38)</p>

## Specifications

| Parameter | Value |
|---|---|
| Degrees of freedom | 12 (3 per leg) |
| Mass | 19.25 kg |
| Femur and tibia length | 200 ± 40 mm each |
| Abduction-axis separation | 176 ± 20 mm |
| Torso length | 525 ± 20 mm |
| Knee orientation | 3 arrangements |
| Actuators | 12 × T-Motor AK10-9 (38 N·m peak) |
| Computer | NVIDIA Jetson AGX Xavier, ROS Noetic |
| Nominal command rate | 100 Hz |
| Structure | Printed PLA/ABS/nylon and aluminium profiles |

![Mechanical design and morphological adjustments](docs/media/morphology.jpg)

## Results

**Hardware and digital twin.** Under identical commands, the joint positions of the robot and its twin differ by 0.023 to 0.092 rad (rms) across four recordings after applying a common time shift of 76 ms. The figure shows the left hind leg during trot.

<p align="center"><img src="docs/media/joint_tracking.png" width="620" alt="Joint trajectories of the left hind leg: reference, hardware, and digital twin"></p>

**Torso leveling.** On a platform with tilt limits of ±10°, the rms torso errors are 0.017 rad in roll and 0.025 rad in pitch.

**Morphology design space.** A quasi-static model predicts that shortening the femur and tibia from 200 to 160 mm reduces the maximum motor torque required to support the robot in trot by 31% at a hip height of 25 cm (from 17.2 to 11.9 N·m). With half the peak torque allocated to static support, the short, nominal, and long configurations together cover hip heights from 16.8 to 46.0 cm, compared with 18.8 to 38.1 cm for the nominal one. These values are model predictions, not measurements.

![Payload and stride predicted by the quasi-static model](docs/media/design_space.png)

## Contents

| Folder | Contents |
|---|---|
| `catkin_ws` | ROS workspace with the controller and the digital twin |
| `cad` | Mechanical design in SolidWorks, with adjustable legs ([details](cad/README.md)) |
| `analysis` | Python scripts for the design space and the hardware/twin comparison ([details](analysis/README.md)) |

The workspace contains three ROS packages:

| Package | Purpose |
|---|---|
| `lupoh_comp_conf2` | Gazebo digital twin: robot model (URDF/xacro and meshes), joint controllers, worlds, and launch files |
| `lupoh_controller` | Body posture and trot controllers, inverse kinematics, knee reversal |
| `ramped_joy` | Converts raw joystick input into ramped commands, which avoids abrupt demands on the actuators |

## Requirements

- Ubuntu 20.04, ROS Noetic, Gazebo 11, Python 3 with NumPy
- An Xbox-type gamepad on `/dev/input/js0`

```bash
sudo apt install ros-noetic-desktop-full ros-noetic-joy ros-noetic-xacro ros-noetic-gazebo-ros-control \
  ros-noetic-ros-controllers python3-catkin-tools python3-numpy gnome-terminal
```

## Build and run

```bash
git clone https://github.com/HugoMorenoJ/Lupoh.git
cd Lupoh/catkin_ws
catkin build
source devel/setup.bash
export GAZEBO_MODEL_PATH=$(rospack find lupoh_comp_conf2)/launch/models:$GAZEBO_MODEL_PATH
roslaunch lupoh_comp_conf2 all_simulation.launch
```

`all_simulation.launch` starts the joystick nodes, loads the robot parameters, starts the controller, writes the leg lengths into the robot model, and then launches Gazebo (`Lupoh.launch`) with the world `launch/world/normal.world`.

## Gamepad

| Input | Action |
|---|---|
| A | Posture mode: move the torso with all four feet on the ground |
| B | Trot, velocity commands in the body frame |
| X | Trot toward a position target in the global frame (simulation) |
| Y | Next knee arrangement, in the cycle `<<`, `<>`, `>>`, `><` |
| Menu (start) | Toggle roll/pitch compensation with the IMU |
| View (back) | Trot modes: toggle automatic rest when there is no command |
| LB / RB | Slower / faster command ramp |

| Axis | Posture mode | Trot, body frame |
|---|---|---|
| Left stick, horizontal | Roll | Yaw rate |
| Left stick, vertical | Torso height | |
| Right stick, vertical | Pitch | Forward velocity |
| Right stick, horizontal | Yaw | Lateral velocity |
| D-pad | Longitudinal and lateral torso displacement | |

## Changing the morphology

The parameters are set in `lupoh_comp_conf2/launch/all_simulation.launch` (lengths in meters).

| Parameter | Meaning |
|---|---|
| `RobLegFF`, `RobLegBF` | Femur length, front and back legs |
| `RobLegFT`, `RobLegBT` | Tibia length, front and back legs |
| `RobLegFS`, `RobLegBS` | Lateral hip offset, front and back legs |
| `RobBodLen`, `RobBodWid` | Longitudinal and lateral hip separation used by the controller |
| `default_height` | Initial torso height |
| `dfx`, `dbx` | Longitudinal offset of the front and back feet |
| `stance_time`, `swing_time`, `time_step` | Gait timing in seconds |

The femur and tibia lengths are applied to both the controller and the simulated model. In this version, the torso dimensions are applied to the controller only; to simulate a different torso, the model must also be edited in `urdf/LupohCompConf2_(Base).urdf`.

## Main topics

| Topic | Type | Direction |
|---|---|---|
| `lupoh_joy/joy_ramped` | `sensor_msgs/Joy` | Input of the controller |
| `lupoh_imu/base_link_orientation` | `sensor_msgs/Imu` | Simulated IMU |
| `angulo_lupoh_real` | `geometry_msgs/Pose2D` | Physical IMU (`x`: roll, `y`: pitch) |
| `lupoh_pose` | `nav_msgs/Odometry` | Simulated torso pose |
| `/lupoh_controller/{FR,FL,BR,BL}_{H,F,T}/command` | `std_msgs/Float64` | Joint references: abduction (H), hip (F), knee (T) |

## Citation

The article is in preparation. Until it is published, please cite this repository as follows.

```bibtex
@unpublished{moreno2026lupoh,
  author = {Moreno, Hugo A. and Moreno, Luis A. and Flores, Gerardo},
  title  = {Lupoh: An open-source quadruped robot with reconfigurable morphology and a digital twin},
  note   = {Manuscript in preparation},
  year   = {2026},
  url    = {https://github.com/HugoMorenoJ/Lupoh}
}
```

## Acknowledgments

The controller and joystick packages are based on [notspot_sim_py](https://github.com/lnotspotl/notspot_sim_py) by **lnotspotl**, which in turn builds on [spotMicro](https://github.com/mike4192/spotMicro) by **mike4192**. Part of the simulation models and worlds come from the [Gazebo models and worlds collection](https://github.com/leonhartyao/gazebo_models_worlds_collection) by leonhartyao. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## License

The original work in this repository, including the mechanical design, is released under the [MIT License](LICENSE). Third-party components keep their own licenses, as listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). In particular, the bundled Gazebo models and worlds collection is distributed under GPL-3.0 and is not covered by the MIT License.
