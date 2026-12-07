# How to reproduce my final-project runs

Nicholas Lepkowski — EEL 4332 final project (IST + campus).
Course checkout: `main`. ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8.10), Goosebot `goosebot_0` from
`hoanbklucky/goose` branch `nav2`, commit `bffaf3cdf2b38f3b5a53a977064e0c787e046ff7`.

## What is in this repository

| Path | What it is |
|---|---|
| `src/goosebot_0/` | Goosebot package copied in Step 1 (only change: `stereo_fps` 20 → 2, see below) |
| `goosebot/nav2_goosebot.yaml` | Nav2 settings, with my two changes (see below) |
| `results/ist_map.yaml`, `results/ist_map.pgm` | My saved IST SLAM map (0.05 m/cell, origin at Home) |
| `results/gps_rtk_comparison/` | Step 9A recording, `comparison.png`, `metrics.json` |
| `results/gps_report.txt` | Printed RMSE / final error from the report command |
| `results/raw_sensors.txt` | Step 9 raw readings (`ros2 topic list -t`, one message per sensor) |
| `results/ist_nav_goals.log` | IST goal results (SUCCEEDED ×3) |
| `results/campus_nav_terminal4.log`, `results/campus_forbidden_goals.txt` | Campus goal results and planner rejections |
| `config/*.rviz` | My RViz layouts (mapping, IST navigation, campus) |
| `vm_tools/` | Helper scripts used because the runs were done headless (see the last section) |

## Changes from the supplied baseline

1. **`goosebot/nav2_goosebot.yaml` — `RotateToGoal` critic added to DWB.** The supplied controller
   had no critic for the final heading, so the robot could stop on the goal point but never finish
   the final turn (Nav2 aborted with "Failed to make progress"). The standard Nav2 `RotateToGoal`
   critic (scale 32, slowing_factor 5) fixed this.
2. **`goosebot/nav2_goosebot.yaml` — `bt_navigator.default_server_timeout` 20 → 2000 ms** (and
   `wait_for_service_timeout: 5000`). Needed on the slow VM, where the simulation ran at 0.1–0.2× real time; with
   20 ms the behaviour tree timed out waiting for the planner.
3. **`src/goosebot_0/urdf/robot.urdf.xacro` — `stereo_fps` 20 → 2.** VM performance only; the
   stereo cameras are not used by the final project. Set it back to 20 on a normal PC if you like
   (rerun the Step 1 build helper afterwards).

Topic names, launch files and the pedestrian mask/footprint/speed limits were not changed.

## Commands (four terminals, each starts with)

```bash
source /opt/ros/jazzy/setup.bash
source ~/goosebot_ws/install/setup.bash
cd ~/courses/eel4332-autonomous-vehicle-labs
```

### IST mapping (Steps 3–5)

```bash
# T1
ros2 launch "$PWD/final_project_simulation/goosebot/world.launch.py" world:="$PWD/final_project_simulation/ist/ist.sdf"
# T2
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true slam_params_file:="$PWD/final_project_simulation/goosebot/slam_goosebot.yaml"
# T3
rviz2 -d final_project_simulation/config/goosebot_mapping.rviz --ros-args -p use_sim_time:=true
# T4: drive Home -> past 1003 -> toward 1012 -> south cross-passage -> past 1066 -> toward 1064 -> Home (~52 m)
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p speed:=0.81 -p turn:=1.73
# save (a longer timeout was needed on the slow VM)
ros2 run nav2_map_server map_saver_cli -f "$PWD/final_project_simulation/results/ist_map" \
  --ros-args -p use_sim_time:=true -p save_map_timeout:=30.0
```

### IST navigation (Step 6)

```bash
# T1: same world command; T2:
ros2 launch "$PWD/final_project_simulation/goosebot/navigation.launch.py" map:="$PWD/final_project_simulation/results/ist_map.yaml"
# T3
rviz2 -d final_project_simulation/config/goosebot_navigation.rviz --ros-args -p use_sim_time:=true
```

2D Pose Estimate at Home = map (0, 0), heading 0. Goals (map frame, x, y, yaw):

| Goal | x (m) | y (m) | yaw (rad) | Result |
|---|---|---|---|---|
| Near 1003 (hallway) | 5.85 | −3.10 | −0.50 | SUCCEEDED |
| Near 1066 (hallway centre) | 10.27 | 5.32 | 0.15 | SUCCEEDED |
| Home | 0.00 | 0.00 | 0.00 | SUCCEEDED |

The map frame starts at the robot's spawn pose (world (24.85, 0), yaw π), so world = (24.85 − x, −y).

### Campus raw sensors, node graph and GPS comparison (Step 9 / 9A)

```bash
# T1
ros2 launch "$PWD/final_project_simulation/goosebot/world.launch.py" world:="$PWD/final_project_simulation/campus/campus.sdf" gps_profile:=comparison
# inspection
ros2 topic list -t ; ros2 topic echo /gps/fix --once ; ros2 topic echo /gps/rtk_fix --once
ros2 topic echo /imu/data --once ; ros2 topic echo /joint_states --once ; ros2 topic echo /scan --once
ros2 run rqt_graph rqt_graph
# fresh world, then T2
ros2 launch "$PWD/final_project_simulation/goosebot/gps_compare.launch.py" output:="$PWD/final_project_simulation/results/gps_rtk_comparison"
# after READY: 15.9 m loop  Home -> (-135.88, 164.16) -> (-137.44, 164.52) -> Home, stop, wait 3 s, Ctrl+C T2
python3 final_project_simulation/goosebot/gps_compare.py report --input final_project_simulation/results/gps_rtk_comparison
```

| Estimate | Horizontal RMSE (m) | Final position error (m) |
|---|---|---|
| A — odometry + IMU | 0.070 | 0.093 |
| B — A + ordinary GPS | 0.273 | 0.090 |
| C — A + RTK-like GPS | 0.025 | 0.036 |

Controlled (+15 % scale): A 0.474 / 0.085, B 0.433 / 0.053, C 0.026 / 0.036.

### Campus GPS navigation (Step 9B)

```bash
# T1
ros2 launch "$PWD/final_project_simulation/goosebot/world.launch.py" world:="$PWD/final_project_simulation/campus/campus.sdf" gps_profile:=rtk
# T2 (wait for GPS_LOCALIZATION_READY, CAMPUS_MAP_READY, Nav2 active)
ros2 launch "$PWD/final_project_simulation/goosebot/gps_navigation.launch.py" profile:=rtk reference_map:="$PWD/final_project_simulation/campus/reference.yaml"
# T3
rviz2 -d final_project_simulation/config/goosebot_campus_gps.rviz --ros-args -p use_sim_time:=true
# T4
python3 final_project_simulation/goosebot/gps_goal.py --waypoint A && \
python3 final_project_simulation/goosebot/gps_goal.py --waypoint B && \
python3 final_project_simulation/goosebot/gps_goal.py --home
```

Forbidden-goal checks (map = GPS east/north metres), both rejected with "Goal Coordinates … was in lethal cost":
grass 8 m west of Home (−146.27, 157.53) and an asphalt motor lane (−266.90, 147.90).

## How the runs were done (headless VM)

The runs were done on a cloud Ubuntu 24.04 VM without a GPU (ROS 2 Jazzy from RoboStack/conda,
virtual display, software rendering), so I made a few adjustments:

- **Keyboard driving** was replaced by `vm_tools/drive_route.py`, which publishes `/cmd_vel` along a
  route through the supplied reference grid. It steers with `/ground_truth/pose`, the way a person
  watches Gazebo while driving. Nothing from it goes into SLAM, AMCL, the EKFs or the GPS filters.
- **RViz Nav2 Goal / 2D Pose Estimate clicks** were replaced by `vm_tools/nav_goals.py` (sends
  `NavigateToPose`) and a published `/initialpose` at Home.
- `vm_tools/gt_log.py` logs ground truth for **checking arrivals only**.
- The Gazebo GUI was not shown during navigation because there wasn't enough memory for it. The videos show RViz.
