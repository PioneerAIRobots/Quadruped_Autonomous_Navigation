<div align="center">

# 🐕‍🦺 Quadruped Autonomous Navigation

### A robot dog that maps a room, walks through it, and fetches things with its own arm

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros&logoColor=white)
![Gazebo Classic 11](https://img.shields.io/badge/Gazebo-Classic_11-F58113)
![Nav2](https://img.shields.io/badge/Nav2-autonomous-00A3E0)
![Python](https://img.shields.io/badge/Python-3.10-3776AB?logo=python&logoColor=white)
![Ubuntu 22.04](https://img.shields.io/badge/Ubuntu-22.04-E95420?logo=ubuntu&logoColor=white)
![License](https://img.shields.io/badge/License-Apache_2.0-green)

<a href="docs/media/demo.mp4"><img src="docs/media/hero.gif" width="90%" alt="The robot dog finds a red box, picks it up, carries it across the room and puts it on a green table"></a>

**[▶ Watch the 42-second video with sound](docs/media/demo.mp4)**

**[🎓 Free video course: build this robot dog step by step (YouTube playlist)](https://www.youtube.com/playlist?list=PLRRLcveNYrIw)**

[Quick start](#-quick-start) • [Pick and place](#-pick-and-place) • [How it works](#-how-it-works) • [Results](#-results) • [Troubleshooting](#-troubleshooting)

</div>

---

## ✨ What it does

| | |
|---|---|
| 🗺️ **Maps and navigates** | Builds a map with a 32-beam 3D LiDAR and SLAM, then plans its own way to any goal you click |
| 🐾 **Trots like a dog** | Two diagonal feet at a time, on 12 torque-controlled leg joints |
| 👁️ **Sees** | Finds the object and the drop-off table with its front depth camera |
| 🦾 **Grabs and delivers** | A 6-axis arm with a gripper picks the object up and places it at the next goal |
| 🚧 **Avoids low obstacles** | Marks things the flat laser scan misses, such as a 10 cm step |

Everything runs in **simulation**. It has not been tried on a real robot.

## 📦 Pick and place

| 1. Find | 2. Grab |
|:---:|:---:|
| ![The camera finds the red box](docs/media/1_find.gif) | ![The arm grips the box and lifts it](docs/media/2_grab.gif) |
| **3. Carry** | **4. Place** |
| ![The robot trots across the room with the box](docs/media/3_carry.gif) | ![The robot puts the box on the green table](docs/media/4_place.gif) |

## 🧭 Navigation

<div align="center">
<img src="docs/media/navigation_rviz.gif" width="62%" alt="RViz showing LiDAR points, the map and the costmap around the robot">
<br><em>What the robot knows: LiDAR points, the map, and the zones it keeps away from</em>
</div>

## 🤖 The robot

<div align="center">
<img src="docs/media/robot_parts.jpg" width="75%" alt="The robot with its depth camera, 3D LiDAR, arm and legs labelled">
<br><br>
<img src="docs/media/cad_rviz_gazebo.jpg" width="95%" alt="The same robot in SolidWorks, RViz and Gazebo">
</div>

Designed in SolidWorks, then exported to URDF.

| Sensor | Topic |
|---|---|
| 32-beam 3D LiDAR | `/lidar/points` (flattened to `/scan`) |
| Front depth camera | `/camera/front/image_raw`, `/camera/front/depth/image_raw` |
| Fisheye, side and rear cameras | for example `/left_camera/left_camera/image_raw` |
| IMU | `/imu/data` |
| Three ultrasonic sensors and a time-of-flight sensor | `/tof/range` and others |
| Foot contacts | `/foot_contacts/{FL,FR,RL,RR}` |

## 🚀 Quick start

You need **Ubuntu 22.04** (WSL2 works too) with **[ROS 2 Humble](https://docs.ros.org/en/humble/Installation.html)**.

**1. Get the code**

```bash
git clone https://github.com/PioneerAIRobots/Quadruped_Autonomous_Navigation.git
cd Quadruped_Autonomous_Navigation
```

**2. Install what it needs, and build**

```bash
source /opt/ros/humble/setup.bash
sudo apt update
sudo apt install -y python3-rosdep python3-colcon-common-extensions
sudo rosdep init     # only the first time; ignore it if it says it already exists
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

**3. Run it**

| I want to... | Command |
|---|---|
| 🎬 Watch the whole fetch mission | `ros2 launch unitree_b2_bringup pick_place.launch.py auto:=true` |
| 🖱️ Give the fetch goals myself | `ros2 launch unitree_b2_bringup pick_place.launch.py` |
| 🗺️ Only navigate | `ros2 launch unitree_b2_bringup navigation.launch.py` |
| 🔍 Only look at the robot model | `ros2 launch unitree_b2_description display.launch.py` |

Start-up takes about a minute. A full fetch mission takes about 5 minutes.

### Giving the goals yourself

1. Wait for `ready: send a goal facing the red object` in the terminal.
2. In RViz, press **2D Goal Pose**, click near **x -0.6, y 0.6** and drag towards **+y**.
3. The robot walks there, finds the red box and picks it up. Wait for `holding it: send the next goal`.
4. Set a second goal near **x 0.7, y -0.7**, dragging towards **-y**. It finds the green table and puts the box down.

It ends with `PLACED it`, or with `FAILED:` and the reason.

### Useful options

| Option | Default | What it does |
|---|---|---|
| `gait.gait:=trot` / `walk` / `crawl` | `trot` | How it walks |
| `rviz:=false gui:=false` | on | Run without windows |
| `use_mesh:=false` | `true` | Simple shapes instead of the CAD meshes |
| `low_obstacles:=false` | `true` | Turn off low-obstacle detection |

## 🧠 How it works

```mermaid
flowchart LR
    L[3D LiDAR] --> S[2D scan] --> M[SLAM Toolbox]
    L --> O[low_obstacles.py]
    M --> N[Nav2]
    O --> N
    N -->|cmd_vel| G[gait_controller.py]
    G -->|12 joint torques| R((Robot))
    C[Depth camera] --> D[object_detector.py]
    D --> P[pick_place.py]
    N -->|goal reached| P
    P -->|last metre| G
    P -->|arm and gripper| R
```

| Script | Job |
|---|---|
| [`gait_controller.py`](src/unitree_b2_bringup/scripts/gait_controller.py) | Turns speed commands into leg motion. The legs act like springs, so they absorb the ground |
| [`object_detector.py`](src/unitree_b2_bringup/scripts/object_detector.py) | Finds red and green by colour, then uses depth to get a position in metres |
| [`pick_place.py`](src/unitree_b2_bringup/scripts/pick_place.py) | Runs the mission: walk up, reach, grab, carry, place, then check with the side camera |
| [`low_obstacles.py`](src/unitree_b2_bringup/scripts/low_obstacles.py) | Adds obstacles 5 to 50 cm high to the Nav2 costmaps |

```
src/
├── unitree_b2_description/   robot model: xacro, meshes, RViz layouts
└── unitree_b2_bringup/       launch files, controllers, Nav2 settings, worlds, scripts
docs/
├── ENGINEERING_NOTES.md      every problem met, what caused it and what fixed it
└── media/                    the pictures and video on this page
```

## 📊 Results

All measured in Gazebo.

| Test | Result |
|---|---|
| Fetch mission, automatic goals | 5 of 5 delivered, box within 2 cm of the table centre in the 4 measured runs |
| Fetch mission, goals sent by hand | 1 of 1 complete run delivered; 2 earlier runs hit the test's time limit while putting the box down |
| Navigate to (2.0, -3.5) | 3 of 3 reached, 53 to 64 s simulated |
| Navigate around a 10 cm step | 5 of 5 reached, 0.09 to 0.13 m clear |
| Falls in these tests | 0 |

These are small samples, so read them as "it works", not as a success rate.

### Known limits

- Objects are recognised **by colour only**: red is picked up, green is the destination.
- The object needs flat sides. A round can slowly turned in the gripper during the walk.
- Position comes from the simulator, not from leg odometry. A real robot would need its own estimate.
- It cannot stand up again after a fall.
- The gripper slides in the simulation, which differs from the original CAD design.

## 🛠 Troubleshooting

| Problem | Try |
|---|---|
| Nothing moves after 2 minutes | Gazebo or SLAM sometimes fails to start. Press Ctrl+C and launch again |
| Very slow, or a black Gazebo window on WSL2 | Use the graphics card. For NVIDIA: `export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA` before launching |
| Gazebo still running after closing | `killall gzserver gzclient` (this stops every Gazebo on the computer) |

The full story, with measurements, is in **[docs/ENGINEERING_NOTES.md](docs/ENGINEERING_NOTES.md)**.

## 🗺 Roadmap

- [x] SolidWorks model exported to URDF
- [x] Torque-controlled trot
- [x] SLAM and Nav2 navigation
- [x] Camera-guided pick and place
- [ ] Odometry from the legs and IMU
- [ ] Recognise objects by shape, not only colour
- [ ] Get up after a fall

## 📄 License

[Apache 2.0](LICENSE)

This is an independent project inspired by robots of the Unitree B2 class. It is not affiliated with or endorsed by Unitree Robotics.

<div align="center">

**If this helped you, give it a ⭐. What should it fetch next? Open an issue and say so.**

</div>
