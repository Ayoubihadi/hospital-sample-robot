<p align="center"><img src="docs/images/banner.webp" alt="The robot holding a tray with a rack of sample tubes" width="100%"></p>

<p align="center">
  <a href="README.fr.md">Version française</a> ·
  <a href="#the-mission">The mission</a> ·
  <a href="#how-it-works">How it works</a> ·
  <a href="#web-interface">Web interface</a> ·
  <a href="#getting-started">Getting started</a> ·
  <a href="#results-and-limits">Results and limits</a>
</p>

A TurtleBot2 that picks up racks of sample tubes, carries them from room to room and drops them off, without anyone driving it. It finds its way with a LiDAR, lines itself up at each station with a camera, moves the rack with a small lifting arm, and returns to its charger when the round is finished. Staff control it from a web page.

This is a student robotics project, tested in a school building with demonstration tubes. It is not a medical device.

<p align="center"><img src="docs/images/mission-replay.gif" alt="Animation of the full mission on the map of the building" width="100%"></p>
<p align="center"><sub>The full round on the map the robot built with its LiDAR. The route is computed for this animation; it is not a recording.</sub></p>

## The mission

The robot brings an empty rack to the first lab, takes the full one waiting there, delivers it to the second lab and goes back to charge. Each station is a blue bin on a support, with an ArUco marker on the wall above it.

<p align="center"><img src="docs/images/stations.webp" alt="The four stations with their detected ArUco markers" width="100%"></p>

| Stop | Marker | What happens |
|---|---|---|
| Storage | 0 | Picks up an empty rack |
| Lab 1, first bin | 1 | Drops off the empty rack |
| Lab 1, second bin | 2 | Picks up a full rack |
| Lab 2 | 3 | Drops off the full rack |
| Charger | none | Docks by infrared and charges |

If the robot cannot reach a stop, it raises an alert and tries to go back to its charger by itself.

<p align="center"><img src="docs/images/doorway.gif" alt="The robot leaving a room through a doorway, next to the RViz view" width="82%"></p>
<p align="center"><sub>Leaving the start room, 4x speed. Left: the robot. Right: the same doorway in RViz, with the local costmap and the planned path.</sub></p>

## How it works

<p align="center"><img src="docs/images/architecture.png" alt="Architecture: web browser, Raspberry Pi software, hardware" width="100%"></p>

Everything runs on the Raspberry Pi on board. No cloud service is involved.

**Navigation.** The map comes from SLAM Toolbox. AMCL localises the robot on it, and Nav2 plans with NavFn and follows the path with Regulated Pure Pursuit. When the arm holds a tray, the mission runner tells Nav2 that the robot has become longer and wider.

**Docking at a station.** Nav2 is good to within a few centimetres, which is not enough for the arm. From about 1.2 m, the camera takes over.

<p align="center"><img src="docs/images/docking.png" alt="Docking profile: Nav2 stop, curve, straight approach, stop" width="100%"></p>

The heading comes from the wheel encoders, corrected by the camera, and the delay of the image is compensated. Each marker has its own target, recorded once with the robot placed by hand in the ideal position.

**The arm.** An Arduino drives a vertical rail and a linear actuator. The ROS node sends `grasp` or `deposit` and waits for the arm to confirm before the robot moves again.

<table>
<tr>
<td width="46%"><img src="docs/images/charging.jpg" alt="The robot on its charger, seen from above"></td>
<td>

**Charging.** The Kobuki charger sends infrared beams. `kobuki_dock.py` is a Python port of the official Kobuki docking algorithm, written because the original package could not be built on this setup.

Two things were added. The base ignores part of small speed commands, so each command is corrected with a measured response table. If the robot touches the charger without charging, it turns gently on the spot until the contacts meet.

</td>
</tr>
</table>

The problems met along the way, and how they were solved, are in the [engineering notes](docs/engineering-notes.md).

## Web interface

The robot serves its own website on the local network. It is available in French and English.

<p align="center"><img src="docs/images/web-dashboard.png" alt="Dashboard with live position and battery" width="100%"></p>

**For care staff**, without a login: check the state of the robot, start a round, follow it step by step, look through its camera.

<table>
<tr>
<td width="64%"><img src="docs/images/web-mission.png" alt="Mission page with map and progress"></td>
<td><img src="docs/images/web-start.png" alt="Checklist before starting a round"><br><br>A short checklist comes before each start. The emergency stop stays visible on every page.</td>
</tr>
</table>

<p align="center"><img src="docs/images/web-camera.png" alt="Live camera page" width="80%"></p>

**For technicians**, behind a code: create a map by driving the robot, place the stations, choose what the arm does at each one and calibrate its marker. No terminal and no ROS knowledge needed.

<p align="center"><img src="docs/images/web-maps.png" alt="Map management" width="100%"></p>
<p align="center"><img src="docs/images/web-stations.png" alt="Station editor and marker calibration" width="100%"></p>

## Hardware

<p align="center"><img src="docs/images/hardware.webp" alt="Annotated photo of the robot" width="100%"></p>

| Part | Role |
|---|---|
| TurtleBot2 (Kobuki base) | Wheels, encoders, bumper, infrared receivers, charging contacts |
| Raspberry Pi 5 | Runs all the software |
| RPLIDAR A1 | Mapping and localisation |
| Intel RealSense D435 | Marker detection (colour image only) |
| Arduino, motor driver, rail, actuator | Lifting arm |
| Foam tray, about 35 × 15 × 7 cm | Carries one rack |
| Four ArUco markers, 10 cm, `DICT_4X4_50` | One per station |

<p align="center"><img src="docs/images/station-kit.jpg" alt="Station parts: bins, markers, trays, racks and supports" width="62%"></p>

## Getting started

You need a TurtleBot2 with the hardware above, Ubuntu 24.04 and ROS 2 Jazzy.

**1. Install the packages**

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-rplidar-ros ros-jazzy-realsense2-camera ros-jazzy-cv-bridge \
  python3-opencv python3-yaml python3-numpy tmux
```

The Kobuki driver ([kobuki_ros](https://github.com/kobuki-base/kobuki_ros)) is built from source in `~/kobuki_ws`, and the arm package in `~/ros2_ws`. The launcher also sources `~/turtlebot2_ws` for the camera. The serial ports must be named `/dev/kobuki` and `/dev/rplidar`.

**2. Copy the project to the robot**

```bash
git clone https://github.com/ayoubihadi/hospital-sample-robot.git
cd hospital-sample-robot
bash install.sh          # copies everything into ~/turtlebot2_config
```

**3. Start the robot, on its charger**

```bash
cd ~/turtlebot2_config
bash tb2_all.sh start    # one tmux screen, one pane per component
```

**4. Run a mission**

From the website:

```bash
python3 ihm_robot.py     # then open http://ROBOT_ADDRESS:8080
```

Or from the terminal:

```bash
python3 nav_cycle.py                                            # shows the plan, nothing moves
python3 nav_cycle.py --go --aruco --curve --arm --charge --wait 0   # full mission
```

The map, stations and marker targets in `config/` belong to our building. Create your own from the technical area of the website before running a mission.

## Repository

| Folder | Content |
|---|---|
| [`robot/`](robot) | Mission runner, docking, launcher, Nav2 to Kobuki bridge |
| [`web/`](web) | Web interface, one Python file |
| [`arm/`](arm) | ROS 2 package that talks to the Arduino |
| [`config/`](config) | Nav2 and SLAM settings, map, stations, marker targets |
| [`docs/`](docs) | Engineering notes and images |

Comments in the code and messages in the terminal are in French.

## Results and limits

| Point | Measured or observed |
|---|---|
| Side position at a station | About ±1 cm |
| Wheel odometry | Within about 2 % |
| Map loop closure | 3 cm and 4° |
| Full mission with the arm | Done on the real robot |

Known limits:

- **Obstacle safety is not finished.** Speed commands reach the base before Nav2's Collision Monitor, and the path follower's collision check is off while the arm holds a tray. Someone must watch the robot, with the physical stop within reach.
- **Charging** works best when the robot arrives in the centre or slightly to one side. The approach point is shifted for that reason, and a contact can still miss.
- **Dropping off** relies on the ±1 cm position. A funnel-shaped seat in each bin would make it more tolerant.
- A single trip between two chosen stations is not available yet.

## Licence and credits

Code under the [MIT licence](LICENSE). `kobuki_dock.py` is adapted from [kobuki_core](https://github.com/kobuki-base/kobuki_core) by Yujin Robot, under the BSD licence: see [third-party notices](THIRD_PARTY_NOTICES.md).

Built with ROS 2, Nav2, SLAM Toolbox and OpenCV.
