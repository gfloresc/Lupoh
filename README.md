# Lupoh

*Lupoh* is a reconfigurable quadruped robot with twelve actuated joints. Its femur and tibia lengths, torso dimensions, and knee orientation can be adjusted, so that morphology can be treated as an experimental variable. This repository accompanies the article

> H. A. Moreno, L. A. Moreno, and G. Flores, "Lupoh: An open-source reconfigurable quadruped with a digital twin for morphology studies," manuscript in preparation, 2026.

## Contents

The repository is a catkin workspace (`catkin_ws`) with three ROS packages:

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

## Acknowledgments

The controller and joystick packages are based on [notspot_sim_py](https://github.com/lnotspotl/notspot_sim_py) by **lnotspotl**, which in turn builds on [spotMicro](https://github.com/mike4192/spotMicro) by **mike4192**. Part of the simulation models and worlds come from the [Gazebo models and worlds collection](https://github.com/leonhartyao/gazebo_models_worlds_collection) by leonhartyao. See [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).

## License

The original work in this repository is released under the [MIT License](LICENSE). Third-party components keep their own licenses, as listed in [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). In particular, the bundled Gazebo models and worlds collection is distributed under GPL-3.0 and is not covered by the MIT License.
