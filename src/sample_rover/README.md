# sample_rover (`rover_ws`) — Task 1: depth-camera mapping + planning

ROS 2 **Jazzy** + Gazebo **Harmonic**.

Workspace: `~/rover_ws`  
Package: `sample_rover`

## Task 1

- Depth camera (RGB-D, D435-like) on the rover: `urdf/rover.urdf.xacro`
- Gazebo bridges for image/depth/camera_info/points: `launch/gazebo.launch.py`
- Room world: `worlds/room.world`
- Depth image -> LaserScan: `launch/depth_to_scan.launch.py`
- SLAM Toolbox config: `config/mapper_params_online_async.yaml`
- Nav2 params for this small rover: `config/nav2_params.yaml`
- Convenience launches: `mapping.launch.py`, `navigation.launch.py`, `task1_map_plan.launch.py`
- Short command helper: `~/rover_ws/rover.sh`

---

## Build

```bash
cd ~/rover_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

Or simply:

```bash
~/rover_ws/rover.sh build
```

---

## Simplified launch commands 
### 1. Start the simulation
```bash
~/rover_ws/rover.sh sim
```

This loads `room.world` by default.

### 2. Start mapping
```bash
~/rover_ws/rover.sh map
```

### 3. Drive the rover to build the map
```bash
~/rover_ws/rover.sh drive
```

Drive **slowly** and follow this pattern:

1. Drive forward along one wall.
2. Turn gently and follow the next wall.
3. Go around the room once, then pass through the middle between obstacles.
4. Return close to where you started so loop closure can correct drift.

Avoid spinning in place, sharp turns, and hitting walls. The camera only sees about
**87 degrees** in front, so the rover must actually travel to reveal new geometry.

### 4. Open RViz to see the map
```bash
~/rover_ws/rover.sh rviz
```

In RViz set **Fixed Frame = `map`** and add:
- `Map` -> `/map`
- `TF`
- `RobotModel`
- `LaserScan` -> `/scan`
- `Image` -> `/camera/image`
- `PointCloud2` -> `/camera/points`

### 5. Add planning with Nav2
While the sim and mapping are running:

```bash
~/rover_ws/rover.sh nav
```

Then in RViz use **2D Goal Pose**.

### 6. Save the map
```bash
~/rover_ws/rover.sh save room_map
```

Saved files go to: `~/rover_ws/maps/room_map.yaml` and `room_map.pgm`.

### 7. Check what is running
```bash
~/rover_ws/rover.sh check
```

### 8. Kill stale Gazebo/ROS processes
If Gazebo opens and closes fast, or you see `Visual: [ground_plane] already exists`, an old Gazebo is still running. Clean it first:

```bash
~/rover_ws/rover.sh clean
```

Then run `rover.sh sim` again.

If you see `Ogre::ItemIdentityException` / `material datablock ... already exists`, that means the Sensors/Imu system plugins were declared twice. They are now declared **only in the world file**, not in the URDF. Keep it that way.

### Mapping launch failed with `TRANSITION_CONFIGURE`?

That means **two SLAM Toolbox nodes** were running at once. Only one may exist. Clean just the mapping side (Gazebo stays open):

```bash
~/rover_ws/rover.sh cleanmap
~/rover_ws/rover.sh map
```

`rover.sh map` now refuses to start if a SLAM node is already active, so this cannot happen again.

### Map is smeared / walls stamped at many angles ("double-walling")?

This is **scan matching**, not odometry. We verified the Gazebo pose and odom TF match exactly.
The stock slam_toolbox config assumes a 360-degree lidar, but our depth camera sees only
87 degrees. The config is now tuned for that:

- `use_scan_barycenter: false` — the camera scan is offset from the rover; the barycenter
  of a narrow scan moves as different walls enter view, which injects fake rotation.
- `minimum_travel_distance: 0.1`, `minimum_travel_heading: 0.15` — insert scans more often.
- `loop_search_maximum_distance: 10.0`, `correlation_search_space_dimension: 1.0` —
  let the matcher correct larger accumulated error and close loops.
- `max_laser_range: 4.0` — matches the scan range instead of the lidar default of 20 m.

To get a clean map:

```bash
~/rover_ws/rover.sh cleanmap
~/rover_ws/rover.sh map
```

Restart RViz too, so it does not keep displaying the old map. Then follow the driving
pattern in step 3. Do not spin in place.

If it still smears, widen the camera FOV in `urdf/rover.urdf.xacro`
(`<horizontal_fov>`) toward ~2.0 rad and rebuild — a wider view gives scan matching
much more overlap.

### 9. One-shot launch
Sim + depth->scan + SLAM + Nav2 + RViz in one command:

```bash
~/rover_ws/rover.sh all
```

---

`rover.sh sim` starts Gazebo/world/rover/camera.

`rover.sh map` only starts:

- `depthimage_to_laserscan` -> `/scan`
- `slam_toolbox` -> `/map`

### Which world opens?

- `~/rover_ws/rover.sh sim` -> `room.world`
- `~/rover_ws/rover.sh sim obstacles` -> `obstacles.world`
- `~/rover_ws/rover.sh sim mars` -> `mars.world` once you add it
- `~/rover_ws/rover.sh all` -> `room.world`

Confirm the loaded world with:

```bash
gz model -l
```

For `room.world` you should see `ground_plane`, `wall_north`, `wall_south`, `wall_east`, `wall_west`, `box_1`, `box_2`, `cylinder_1`, `inner_wall`, and `sample_rover`.

---

## Mars surface world (next)

There is no `mars.world` yet. When you create it:

1. Put it here:

```bash
~/rover_ws/src/sample_rover/worlds/mars.world
```

2. Rebuild once:

```bash
~/rover_ws/rover.sh build
```

3. Run it:

```bash
~/rover_ws/rover.sh sim mars
```

Or one-shot:

```bash
~/rover_ws/rover.sh all mars
```

You can also pass any absolute world path:

```bash
~/rover_ws/rover.sh sim /home/jithin/rover_ws/src/sample_rover/worlds/mars.world
```

List available worlds:

```bash
~/rover_ws/rover.sh worlds
```

---

## Raw `ros2` commands (same thing, long form)

### Build
```bash
cd ~/rover_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

### Terminal 1 - Sim
```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
ros2 launch sample_rover gazebo.launch.py
```

For another world:

```bash
ros2 launch sample_rover gazebo.launch.py \
  world:=$HOME/rover_ws/install/sample_rover/share/sample_rover/worlds/mars.world
```

### Terminal 2 - Mapping
```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
ros2 launch sample_rover mapping.launch.py
```

### Terminal 3 - Drive
```bash
source /opt/ros/jazzy/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

### Nav2
```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
ros2 launch nav2_bringup navigation_launch.py \
  use_sim_time:=true \
  params_file:=$HOME/rover_ws/install/sample_rover/share/sample_rover/config/nav2_params.yaml
```

### One-shot
```bash
source /opt/ros/jazzy/setup.bash
source ~/rover_ws/install/setup.bash
ros2 launch sample_rover task1_map_plan.launch.py
```

For Mars:

```bash
ros2 launch sample_rover task1_map_plan.launch.py \
  world:=$HOME/rover_ws/install/sample_rover/share/sample_rover/worlds/mars.world
```

---

## Topic flow

```text
/camera/depth_image  ->  depthimage_to_laserscan  ->  /scan  ->  slam_toolbox  ->  /map
                                                                  Nav2  ->  /cmd_vel  ->  rover
```

Bridged camera topics:

- `/camera/image`
- `/camera/depth_image`
- `/camera/camera_info`
- `/camera/points`

Useful checks:

```bash
ros2 topic list | grep -E "camera|scan|map|odom|cmd_vel|tf"
ros2 topic hz /camera/depth_image
ros2 topic hz /scan
ros2 topic echo /odom --once
ros2 run tf2_tools view_frames
```

---

## Algorithms and process (study notes)

### 1. Sensor: depth camera (no physical lidar)

- The rover has a Gazebo `rgbd_camera` (D435-like).
- It publishes color image, depth image, camera info, and point cloud.
- We do **not** use a real 2D lidar.

### 2. Depth image -> fake 2D laser scan

- Node: `depthimage_to_laserscan`
- Input: `/camera/depth_image` + `/camera/camera_info`
- Output: `/scan` (`sensor_msgs/LaserScan`)
- It takes a horizontal slice of the depth image and converts depth values to ranges.
- This is a “virtual lidar” for 2D SLAM/Nav2. The real sensor is still the depth camera.

### 3. Mapping: SLAM Toolbox (online async)

- Package: `slam_toolbox`
- Mode: `mapping` (online async)
- Input: `/scan` + TF (`odom -> base_footprint`) 
- Output: `/map` and TF (`map -> odom`)
- Algorithm type: 2D graph-based SLAM with scan matching + loop closure.
- Important frames:
  - `map` = fixed world/map frame
  - `odom` = smooth but drifting frame from wheel odometry
  - `base_footprint` = robot base

### 4. Localization on a saved map: AMCL

- Package: `nav2_amcl`
- Used when you run `rover.sh navmap <map.yaml>` (SLAM off).
- Algorithm: **Adaptive Monte Carlo Localization** (particle filter).
- Input: `/scan`, `/map`, TF
- Output: robot pose estimate and `map -> odom` transform.
- You must set **2D Pose Estimate** in RViz first so AMCL knows the starting pose.

### 5. Path planning and control: Nav2

- Package: `nav2_bringup` / Nav2 stack
- Global planner: **NavFn** (`nav2_navfn_planner::NavfnPlanner`)
- Local controller: **MPPI** (`nav2_mppi_controller::MPPIController`)
- Costmaps: local + global costmaps (obstacle/voxel/static/inflation layers)
- Behavior tree navigator coordinates planning, control, and recovery behaviors.
- Output: `/cmd_vel` to the rover (through Nav2 velocity smoother/collision monitor).

### 6. Full process

#### Mapping phase
1. Start Gazebo + rover + depth camera (`rover.sh sim`).
2. Convert depth to `/scan` and run SLAM (`rover.sh map`).
3. Drive slowly around the room (teleop or auto explore).
4. Save map (`rover.sh save room_map`).

#### Planning/navigation phase (saved map)
1. Start Gazebo (`rover.sh sim`).
2. Start depth-to-scan only (needed for `/scan`).
3. Start Nav2 with saved map (`rover.sh navmap ~/rover_ws/maps/room_map.yaml`).
4. In RViz set **2D Pose Estimate** (AMCL initial pose).
5. Send **2D Goal Pose**. Nav2 plans a global path (NavFn), follows it locally (MPPI), and publishes `/cmd_vel`.

### 7. Why maps get smeared

- The fake scan comes from a narrow 87° camera, not a 360° lidar.
- Fast turns reduce scan overlap and break scan matching.
- Wrong TF/frames or duplicate SLAM nodes also break maps.
- Best practice: slow motion, one clean loop, no spinning in place.
---

## VS Code + OpenCode file changes

If you keep a file open in VS Code while OpenCode edits it:

- If the tab has **no unsaved changes**, VS Code reloads the new file automatically.
- If the tab has **unsaved changes**, choose **Revert / Reload**, or run:
  - `Ctrl+Shift+P` -> **File: Revert File**
- Do not type in the same file in VS Code while OpenCode is editing it.
- If you want to keep your unsaved VS Code version, save it as another file first, then compare/merge.
- Optional: enable **Files: Auto Save** in VS Code settings to avoid dirty-file conflicts.

---

## Notes

- For real hardware / RealSense D435IF (Task 2), use `use_sim_time:=false` and RealSense topics instead of Gazebo camera topics.
- The short script is at `~/rover_ws/rover.sh`; run it with no arguments to see help.
