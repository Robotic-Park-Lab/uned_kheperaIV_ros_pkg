# uned_kheperaIV_ros_pkg

> 📖 To understand this repo's branches and its contribution guide, see the [`doc`](https://github.com/Robotic-Park-Lab/uned_kheperaIV_ros_pkg/tree/doc) branch.

ROS 2 packages and configuration files for teleoperating and simulating the Khepera IV differential-drive mobile robot in ROS 2, Webots, Gazebo and Matlab. The goal is a Hardware-in-the-Loop tool that is easy to scale and maintain.

#### Structure

- **doc**. A `.tex` file going into more detail on the repository: ROS diagrams, bibliography, useful links, etc.
- **scripts**. Auxiliary files that are not part of any ROS package: the C programs (`server.c`, `prog-template.c`) that run on the Khepera IV's own onboard Linux via `libkhepera`, Arduino/ESP32 micro-ROS prototypes, and Matlab models. See [scripts/README.md](scripts/README.md).
- **[uned_kheperaiv_config](uned_kheperaiv_config/README.md)**. ROS 2 package. Environment configuration: 3D models (now including what used to be the standalone `uned_khepera_description` package), the unified `experience.launch.py` launch file, and RViz/RQT resources.
- **[uned_kheperaiv_controllers](uned_kheperaiv_controllers/README.md)**. ROS 2 package. C++ controllers for teaching: periodic PID and event-based PID position control, event triggering. Ported from the `benchmark` branch, where it had been developed but never carried over to active development.
- **[uned_kheperaiv_driver](uned_kheperaiv_driver/README.md)**. ROS 2 package. The two drivers: the physical robot's TCP client (talks to the C program on the Khepera IV's own onboard Linux) and, since 2026-11-22, the Webots driver `webots_driver.py`, plus their shared modules.
- **[uned_kheperaiv_gazebo](uned_kheperaiv_gazebo/README.md)**. ROS 2 package (formerly `uned_khepera_gazebo`). Gazebo Classic 11 simulation launch/plugins for the Khepera IV.
- **[uned_kheperaiv_gui](uned_kheperaiv_gui/README.md)**. ROS 2 package. PyQt graphical interface for handling a single Khepera IV robot.
- **[uned_kheperaiv_task](uned_kheperaiv_task/README.md)**. ROS 2 package. High-level mission/task nodes: distance-based and shape-based formation control, plus a Gazebo-specific formation driver.
- **[uned_kheperaiv_webots](uned_kheperaiv_webots/README.md)**. ROS 2 package. Compatibility alias: the Webots driver moved to `uned_kheperaiv_driver` on 2026-11-22.
- **[uned_vicon_gazebo](uned_vicon_gazebo/README.md)**. ROS 2 package. Vicon-to-Gazebo pose bridge (legacy path, revisit once the Gazebo update above is confirmed working).

## Installation :book:

The target is [ROS 2 Humble Hawksbill](https://docs.ros.org/en/humble/index.html) on **Ubuntu 22.04**.

### Prerequisites 📋

##### ROS 2
Install ROS 2 Humble first, following the [official documentation](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html).

##### Webots (for the Webots driver in `uned_kheperaiv_driver`)
```
sudo apt install ros-humble-webots-ros2-driver
```

##### Gazebo Classic (for `uned_kheperaiv_gazebo`, `uned_vicon_gazebo`)
```
sudo apt install ros-humble-gazebo-ros-pkgs
```
Gazebo Classic 11 is the simulator that pairs with ROS 2 Humble (the newer Gazebo/Ignition line pairs with ROS 2 Jazzy and later, not used in this repo).

##### `libkhepera` (for building the onboard program in `scripts/`)
`libkhepera` is K-Team SA's proprietary SDK for the Khepera platform. It is **not vendored in this repo** — no license file grants redistribution (see `AUDIT.md` on the `doc` branch). Obtain it separately (from K-Team, or your own existing copy) and see [scripts/README.md](scripts/README.md) for how to point the build at it.

##### Matlab
TO-DO — no fixed Matlab/Simulink version or toolbox list has been pinned down yet. See [scripts/README.md](scripts/README.md).

##### Dependencies from other lab repositories
Not declared with a rosdep key (no public rosdep index entry) — clone and build in the same workspace:
- **`multi_agent_pkg`**: from [Robotic-Park-Lab/RoboticPark](https://github.com/Robotic-Park-Lab/RoboticPark), required by `uned_kheperaiv_driver` (Webots driver) for multi-agent formation math (Lagrange multipliers for sphere/cone/ellipsoid geometries).

### Building the workspace

```
mkdir -p ~/khepera_ws/src && cd ~/khepera_ws/src
git clone -b humble-dev https://github.com/Robotic-Park-Lab/uned_kheperaIV_ros_pkg
git clone -b humble-dev https://github.com/Robotic-Park-Lab/RoboticPark.git   # for multi_agent_pkg
cd ~/khepera_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## Usage 🔧

### Available launches

| Package / launch file | Description |
|---|---|
| `uned_kheperaiv_config` `experience.launch.py` | Single parametrized launch (`config_file:=<experience>.yaml`, table below): Webots, one driver per robot, central node if `Architecture.mode: centralized`, RViz/RQT, CPU monitor. |
| `uned_kheperaiv_config` `urdf_visualize.launch.py` | Shows `khepera_simple.urdf` in RViz with `robot_state_publisher` + `joint_state_publisher` (model check, no simulator). |
| `uned_kheperaiv_gazebo` `multiple_robot_Gazebo.launch.py` | Gazebo Classic 11: spawns the robots of `Demo_teleop_webots.yaml` in `UNED_RoboticParkLab_invert.world` with `uned_kheperaiv_task/gazebo_driver` (pending Francisco's review, see that package's README). |
| `uned_kheperaiv_gazebo` `demo_formation_Gazebo.launch.py` | Same for `Demo_formation_webots.yaml`; `khepera_gazebo_default.yaml` leaves `task.enable: false`, so no formation runs yet. |
| `uned_kheperaiv_gazebo` `simple_launch.py` | Old SDF-model path with `uned_kheperaiv_controllers/periodic_pid_position_controller` in `simple.world`; **known broken / legacy**. |

Experiences for `experience.launch.py`:

| `config_file` | Description |
|---|---|
| `Demo_teleop_webots.yaml` | 1 virtual Khepera IV in Webots (`KheperaIV_Individual.wbt`), teleoperated. |
| `Demo_formation_webots.yaml` | 4 virtual Khepera IV (`RoboticPark_4KheperaIV.wbt`), distributed square formation by distances (`gradient`). No supervisor: send `formation_run` on `swarm/order` by hand. |
| `Demo_formation_central_webots.yaml` | Same fleet with the formation computed by a central `centralized_formation_controller`, which doesn't exist yet in `uned_kheperaiv_task`; the launch no longer crashes on this file (a real bug, fixed — see `AUDIT.md`), but the demo won't fully run until that node is written. |

`khepera_gazebo_default.yaml` and `vicon_config.yaml` are parameter files, not experiences. Lab-wide experiences with Khepera IV (herding, morphing, hybrid fleets) are in [`RoboticPark/LAUNCHES.md`](https://github.com/Robotic-Park-Lab/RoboticPark/blob/humble-dev/LAUNCHES.md).

### Simulators

- **Webots**: the actively maintained path — see [uned_kheperaiv_driver/README.md](uned_kheperaiv_driver/README.md).
- **Gazebo Classic 11**: see [uned_kheperaiv_gazebo/README.md](uned_kheperaiv_gazebo/README.md) for its current status — it's being brought up to date with the current Gazebo Classic 11 (the version that pairs with ROS 2 Humble).

### Matlab controller
TO-DO

### Hardware-in-the-Loop
TO-DO: Micro-ROS

## Authors ✒️
* **[Francisco José Mañas Álvarez](https://github.com/FranciscoJManasAlvarez)** :envelope: fjmanas@dia.uned.es

## Related publications :paperclip:
