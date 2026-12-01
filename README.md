# Automated Quality Inspection & Sorting Line

A simulated production line in **Gazebo Harmonic + ROS 2 Jazzy**. Products move along a conveyor and pass a camera gate, where OpenCV classifies each one as OK or NOK. A 6-axis arm with a vacuum gripper, controlled by MoveIt 2, then places it in the matching bin.

![Sorting line demo](docs/images/demo.gif)

| Overview | Gate camera (OpenCV) |
|---|---|
| ![Overview](docs/images/overview.png) | ![Gate camera](docs/images/gate_camera.png) |
| **Arm picking a product** | **Arm placing a NOK product** |
| ![Pick](docs/images/pick.png) | ![Place NOK](docs/images/place_nok.png) |

## How it works

```
SPAWN ──> [CONVEYOR] ──> [GATE: camera + sensor] ──> [PICK ZONE] ──> 6-axis ARM ──> OK bin / NOK bin
x=-1.5                         x=-0.8                    x=0.3
```

1. A product (6 cm cube) is spawned on the conveyor.
2. At the **gate**, the conveyor stops and the camera classifies the color: green = **OK**, red = **NOK**, yellow (ambiguous) = **NOK**.
3. The conveyor carries the product to the **pick zone** and stops again.
4. The **arm** picks it with the suction gripper (a real physics joint, not a teleport) and drops it into the correct bin. Then the conveyor restarts.
5. Any error or timeout puts the line into the `ERROR` state: the conveyor stops and an error message is published.

![Top view](docs/images/top_view.png)

## Specifications

| Item | Value |
|---|---|
| Stack | ROS 2 Jazzy, Gazebo Harmonic, ros2_control, MoveIt 2, OpenCV, Python (rclpy) |
| Robot | 6-DOF arm `sorter_arm` + vacuum gripper (custom Gazebo plugin) |
| Robot base / bins | base (0.3, -0.5), OK bin (0.75, -0.85), NOK bin (-0.15, -0.85) |
| Conveyor speed | 0.15 m/s |
| Gate camera | 320×240 RGB, 10 Hz, HSV color classification, 3 votes per product |
| Product | 6 cm cube, 0.15 kg |
| Cycle time | ~21–25 s per product, of which ~15 s is arm motion |
| Test result | 20/20 products sorted correctly, 0 errors (20-product scenario) |

## Packages

| Package | Contents |
|---|---|
| `sorting_line` | Python nodes: line state machine, sensors, OpenCV gate, product spawner, MoveIt robot executor |
| `sorting_description` | Gazebo world, models (conveyor, gate, bins), vacuum gripper plugin, ROS↔Gazebo bridge |
| `sorting_robot_config` | Arm URDF, ros2_control controllers, MoveIt 2 config |

## Installation

```bash
sudo apt install python3-colcon-common-extensions python3-opencv \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-moveit ros-jazzy-xacro

git clone <this-repo-url> sorting_ws && cd sorting_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

> If you use Conda, run `conda deactivate` first. ROS 2 needs the system Python.

## Run in Gazebo

**Terminal 1: simulation**
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 launch sorting_line sim.launch.py count:=5 rviz:=true
```
MoveIt needs about 40 s to start, so the first product appears after that.

**Terminal 2: watch the line**
```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 topic echo /line/state        # WAIT_FOR_PRODUCT -> INSPECT -> PICK ...
ros2 topic echo /sorting/stats     # correct / wrong bin counts
ros2 run rqt_image_view rqt_image_view /gate/image   # gate camera view
```

### Launch parameters (`sim.launch.py`)

| Parameter | Default | Description |
|---|---|---|
| `robot` | `moveit` | `moveit` = real arm, `fake` = no arm (product is removed and placed in its bin) |
| `gate_mode` | `camera` | `camera` = OpenCV classification, `scenario` = quality taken from the scenario file |
| `scenario` | `scenario_20.yaml` | product list (`config/scenario_10.yaml`, `config/scenario_20.yaml`) |
| `count` | `0` | number of products (`0` = whole scenario) |
| `gui` | `true` | show the Gazebo window (`false` = headless) |
| `rviz` | `false` | show RViz with MoveIt |

Examples:
```bash
ros2 launch sorting_line sim.launch.py                     # full 20-product run
ros2 launch sorting_line sim.launch.py robot:=fake         # without the arm (faster)
ros2 launch sorting_line sim.launch.py gui:=false count:=3 # headless test
ros2 launch sorting_line sorting_demo.launch.py failure_rate:=0.2   # logic only, no Gazebo
```

### Main topics

| Topic | Type | Description |
|---|---|---|
| `/quality_result` | `std_msgs/String` | `OK` / `NOK` from the gate |
| `/conveyor/command` | `std_msgs/Bool` | conveyor on/off |
| `/robot/pick_request` | `std_msgs/String` | pick command to the arm (`OK` / `NOK`) |
| `/robot/pick_done` | `std_msgs/Bool` | arm finished |
| `/line/state`, `/line/error` | `std_msgs/String` | line state and error message |
| `/line/reset` | `std_srvs/Trigger` | leave the `ERROR` state |

Line parameters (speeds, timeouts, gate thresholds, bin positions) are in [`src/sorting_line/config/line.yaml`](src/sorting_line/config/line.yaml).

## More details

Full technical documentation (in Polish): [docs/DETAILS_PL.md](docs/DETAILS_PL.md)
