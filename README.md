# Mobile Robot — ROS2 Port (Jazzy / Gazebo Sim)

A ROS2 port of the ROS1 mobile_robot project — the same 4-wheel skid-steer robot, rebuilt on ROS2 Jazzy and Gazebo Sim. Built as a hands-on exercise in migrating a working robotics stack across ROS generations, understanding the real architectural differences rather than just translating syntax.

## Current Status

- Done: **Package structure** — `ament_python` package, built and tested with `colcon`
- Done: **Publisher/Subscriber nodes** — `talker.py` / `listner.py`, using `rclpy`'s class-based node pattern, timers, and entry-point registration
- Done: **Python launch files** — including a launch file that starts multiple nodes together
- Done: **URDF ported and spawning in Gazebo Sim** — robot correctly loads, renders, and simulates physics
- Done: **Differential drive control** — `gz-sim-diff-drive-system` plugin, bridged to ROS2 via `ros_gz_bridge`, confirmed driving via `/cmd_vel`
- Done: **LiDAR sensing** — `gpu_lidar` sensor, bridged to `/scan`, confirmed producing real range data against walls/obstacles
- Done: **SLAM** — slam_toolbox, saved a clean occupancy-grid map of the house world (maps/house_map.yaml)
- Done: **Odometry calibration** — wheel_separation tuned empirically from controlled rotation tests (angular odometry error ~50% → ~1%)
- Done: **Robot model in RViz2** — meshes render alongside TF, map and LaserScan displays
- Done: **Nav2 localization & planning** — nav2_bringup with AMCL on the saved map; global path planning, costmaps and goal execution verified end-to-end in simulation, including routing through a narrow doorway; RViz2 pose and Gazebo pose aligned (same position and heading)
- Done: **Dynamic obstacle avoidance** — an obstacle added in Gazebo while the robot is driving appears in the costmap and the robot re-plans around it
- Done: **Stereo camera** — two Gazebo camera sensors with optical frames, bridged to ROS2; stereo_image_proc produces rectified images, a disparity image and a coloured point cloud (/points2), verified in RViz2
- Done: **Stereo point cloud as a second costmap source** — /points2 reaches the Nav2 local (voxel layer) and global (obstacle layer) costmaps through a filtering node (stereo_relay.py); marks from the stereo source were verified in the costmap voxel grid (see "Stereo Point Cloud in the Nav2 Costmaps")

## Tech Stack

- **ROS2 (Jazzy)**
- **Gazebo Sim** (formerly Ignition Gazebo)
- **rclpy**, **colcon**
- **slam_toolbox**, **Nav2** (AMCL, map_server, planner/controller servers, behavior tree navigator),**ros_gz_bridge**
- **stereo_image_proc** (rectification, disparity, point cloud)

## Repository Structure

```
mobile_robot_ros2/
├── mobile_robot/
│ ├── mobile_robot/ # Python node source (talker.py, listner.py)
│ ├── launch/ # Launch files (talk/listen, display, Gazebo Sim, SLAM)
│ ├── urdf/ # Robot description
│ ├── meshes/ # STL mesh files
│ ├── config/ # SLAM parameters
│ ├── package.xml
│ └── setup.py
└── README.md
```


## Running the Simulation

```bash
# Build the workspace
cd ~/ros2_ws
colcon build
source install/setup.bash

# Spawn the robot in Gazebo Sim
ros2 launch mobile_robot gazebo.launch.py

# Drive it manually
ros2 run teleop_twist_keyboard teleop_twist_keyboard

# Build a map with SLAM (run alongside gazebo.launch.py)
ros2 launch mobile_robot slam.launch.py


# Navigate autonomously on the saved map (run alongside gazebo.launch.py)
ros2 launch mobile_robot nav2.launch.py
# In RViz2: set the 2D Goal Pose

# Stereo depth (run alongside gazebo.launch.py)
ros2 launch stereo_image_proc stereo_image_proc.launch.py \
  left_namespace:=stereo/left right_namespace:=stereo/right \
  approximate_sync:=True
  
# Stereo filter node for the Nav2 costmaps (run after the stereo depth launch)
cd ~/ros2_ws/src/mobile_robot_ros2/mobile_robot/mobile_robot
python3 stereo_relay.py --ros-args -p use_sim_time:=true

# View the robot model and TF frames only (no simulation)
ros2 launch mobile_robot display.launch.py
```

## Stereo Camera

- Two Gazebo camera sensors (320×240, 10 Hz, 60° FOV, 0.06 m baseline) are mounted on stereo_camera_link. Each publishes with its own optical frame (left_camera_optical_frame, right_camera_optical_frame, rotated to the Z-forward / X-right / Y-down convention) through gz_frame_id. The four topics are bridged with ros_gz_bridge:
```
Topic	                                             Type
/stereo/left/image_raw, /stereo/right/image_raw	     sensor_msgs/Image
/stereo/left/camera_info, /stereo/right/camera_info	 sensor_msgs/CameraInfo
```
- Gazebo writes the baseline into the right camera's projection matrix (Tx = -fx × 0.06), so stereo_image_proc can compute depth without extra calibration. It outputs rectified images, /disparity and the point cloud /points2 (view it in RViz2 as a PointCloud2 display with Fixed Frame odom).

- **Limits**: stereo matching needs surface texture. Textured surfaces (a brick wall) give a dense cloud; plain single-colour surfaces give few or no points.

**Facts about the cloud (measured)**
- /points2: PointCloud2 in left_camera_optical_frame, organised (76,800 points, NaN where no match), RELIABLE, about 2–3 Hz in this setup.
- **TF odom** → left_camera_optical_frame: camera at 0.158 m height, level. Point height above the floor = 0.158 − y (y points down in the optical frame, z is the depth).
- **Textured view (brick wall at 0.62 m)**: 44,351 valid points of 76,800. Plain open floor: 0 to a few hundred valid points.

**Configuration**

- stereo observation source in both costmaps (nav2_params.yaml): local costmap voxel_layer, global costmap obstacle_layer, observation_sources: scan stereo in both. Verified in the Nav2 log (Subscribed to Topics: scan stereo). Values used in the tests:
```
yaml
stereo:
  topic: /points2_small
  sensor_frame: left_camera_optical_frame
  data_type: "PointCloud2"
  marking: True
  clearing: True
  min_obstacle_height: 0.05     
  max_obstacle_height: 0.20     # below the lidar plane
  obstacle_min_range: 0.6      
  obstacle_max_range: 1.5       
  raytrace_min_range: 0.0
  raytrace_max_range: 1.5
```

- The topic is /points2_small, the output of the filter node described below, not /points2. The AMCL scan_topic stays scan (lidar only).

##Filter node (stereo_relay.py)

- Subscribes to /points2 (reliable), removes NaN points, keeps only points inside a height and depth band (height 0.05–0.20 m above the floor by default; depth 0.6–1.5 m), and publishes the small cloud as /points2_small with the original header (same frame and timestamp). The band uses the fixed camera height (0.158 m) and assumes a level camera. Two more filters remove sparse false points: a density filter (5 cm cells in the ground plane, a cell needs at least 8 points) and a persistence filter (a 10 cm cell is published only if it was also occupied in the previous cloud).

##How the costmap was checked

- The local costmap voxel grid (/local_costmap/voxel_grid, 60 × 60 columns of 5 cm, 16 height levels of 5 cm) was saved to a file and decoded: the upper 16 bits of each column are one bit per height level. The lidar marks level 4 (0.20–0.25 m); stereo marks fall on levels 0–3, so they can be told apart from the lidar. A test point cloud with known positions (fake_cloud.py) was marked at the expected cells, which confirmed the costmap configuration and the reading method before the stereo cloud was blamed.


### Measured results

| Test | Result |
|---|---|
| Direct subscription of the costmap to `/points2` | Nothing marked, even with wide-open height limits and clearing off |
| Messages received in 30 s, `/points2`: reliable vs. best-effort subscriber | 69 vs. 11 clouds (the costmap subscribes best-effort and receives about 16 %) |
| Costmap via the filter node, clean restart, obstacle in view | Voxel grid: 0 columns with stereo marks before, 5 columns (levels 1–3) with the node running |
| Filter band, textured wall at 0.62 m | 12,360 points in the band of 44,351 valid points |
| Height limit 1.5 cm, range up to 3 m, open view | Bursts of 4 and 49 band points at 2.86–2.99 m depth, heights 2–7 cm (false points) |
| Height limit 1.5 cm, range 0.6–1.5 m, open view | 13 consecutive clouds with 0 band points (one position only) |
| Saved clouds, empty part of the view (0.9–1.7 m straight ahead) | Only floor points; 0 points above 5 cm. About 110 floor points between 2 and 5 cm over 1.1–1.6 m depth |
| Saved clouds, floor height in the computed heights (0.5–1.1 m depth) | p5 / median / p95 = −4.3 / −1.9 / +0.7 cm (floor about 2 cm below the base-frame plane) |
| Saved clouds, other "false" points | Not false: tall, thin vertical structures at the right edge of the 60° view (about 3,200 points at 0.8–0.9 m depth, x ≈ 0.45 m) and a wall at 1.7–1.8 m |
| Filter stages while approaching the table base (band → density → final) | 1.5 m: 140 → 140 → 140; 1.2 m: 514 → 505 → 505 (the filters pass the base points) |
| Navigation to a goal behind the table base (also head-on from 2.5 m) | The robot reached the base. No recovery behaviour was triggered (0 × `Failed to make progress`, 0 × `clear entirely`): the stereo source did not make the robot avoid the base |


**Findings and limits**
- **QoS drop**: the Nav2 observation sources subscribe with best-effort QoS, and the large 76,800-point cloud loses most messages that way. The filter node receives every cloud reliably and republishes a cloud of a few hundred to a few thousand points. The costmap has no QoS override for this topic (checked with ros2 param list).
- **Texture needed**: plain surfaces (the floor, the plain base of the cafe table) give no stereo points. An obstacle must carry texture or have strong edges.
- **Depth error grows with distance**: with f ≈ 277 px (320 px, 60° FOV) and 0.06 m baseline, one pixel of disparity error is roughly z²/(f·B), about 0.06 m at 1 m, 0.14 m at 1.5 m and 0.54 m at 3 m (an estimate from the camera parameters, not measured). Far points have unreliable heights, so the useful range is limited to about 1.5 m. This also matches the 3 m × 3 m local costmap, which cannot store marks further than 1.5 m from the robot.
- **Height limit**: the cafe table in the world has a base plate of 0.56 × 0.56 × 0.04 m (collision geometry), which is below the 5 cm lower limit. A lower limit of 1.5 cm sees the plate edge, but also produces false floor-level points, so the lower limit is set to 5 cm. Obstacles between 5 cm and 20 cm (below the lidar plane) are covered; obstacles lower than 5 cm are not.
- **Recovery behaviour clears real marks**: after Failed to make progress the behaviour tree runs clear entirely the local_costmap, which also removes real stereo marks. Below about 0.6 m stereo gives no valid points, so a cleared obstacle cannot be marked again at close range.
- **Collision monitor** uses only the lidar scan ([scan] source), so it does not react to low obstacles either.
- **Ground plane estimation tried and not used**: fitting the floor plane from the cloud to correct for tilt did not work in this world, because the plain floor gives too few points and the bottom strip of a wall dominates the fit.

## RViz2 Setup (robot model, map, scan)
- Global Options → Fixed Frame: map (use odom if no map/AMCL is running yet)
- RobotModel: Description Source = Topic, Description Topic = /robot_description, Durability Policy = Transient Local (the description is published once, so a volatile subscription misses it)
- TF: enable to check map → odom → dummy_root → body1 → wheels / lidar_link
- Map: Topic = /map, Durability Policy = Transient Local, Reliability = Reliable (the map server latches the map; a volatile display shows "No map received")
- LaserScan: Topic = /scan, Fixed Frame map
- Nav2: set the pose with 2D Pose Estimate (or use the initial_pose in nav2_params.yaml), then 2D Goal Pose
- Stereo: PointCloud2 on /points2_small, Fixed Frame odom; the voxel layer can be viewed as a Map display on /local_costmap/voxel_layer (no inflation)

## Key Engineering Challenges Solved

- **Mesh resource resolution**: Gazebo Sim's `model://` URI resolution failed to locate mesh files despite correct package structure, causing rendering errors in both Gazebo Sim and RViz2. Fixed by adding the package's share directory to `GZ_SIM_RESOURCE_PATH`.
- **Duplicate sensor-system plugin crash**: Loading the robot alongside any world file beyond Gazebo's built-in empty world caused a hard `Ogre::ItemIdentityException` crash. Root cause: both the world file and the robot's own URDF declared the `gz-sim-sensors-system` plugin, causing Gazebo's rendering engine to attempt duplicate scene/material initialization. Removing the redundant URDF-level plugin declaration (letting the world provide it once) resolved the crash.
- **Missing TF broadcast from odometry**: The `DiffDrive` plugin computed odometry internally but never published it as a TF transform, since Gazebo Sim requires explicit `odom_topic`/`frame_id`/`child_frame_id`/`tf_topic` parameters (unlike Gazebo Classic's simpler `broadcastTF` flag). Diagnosed by checking Gazebo's internal topics directly (`gz topic -l`) and comparing against ROS2's TF tree.
- **Gazebo-to-ROS2 bridge gaps**: Odometry and joint-state data existed inside Gazebo's internal transport system but were never reaching ROS2, since `ros_gz_bridge` requires each topic to be explicitly bridged with a matching ROS2/Gazebo message-type pair. Diagnosed by checking `gz topic -l` against `ros2 topic list` directly.
- **URDF-to-SDF fixed-joint lumping**: Gazebo Sim's URDF-to-SDF conversion merges links connected by fixed joints into their parent by default, which silently absorbed the LiDAR link into the robot's root link, corrupting the sensor's published frame name and breaking SLAM's TF lookups. Fixed by adding `preserveFixedJoint` to the relevant joint, plus a `static_transform_publisher` bridging Gazebo's auto-generated hierarchical frame name to the robot's actual URDF frame name.
- **Systematic root-cause tracing**: A `/map` topic that existed but never published data was traced through a complete diagnostic chain — verifying scan data, TF chain completeness, node lifecycle state, subscriber connections, and finally the params-file installation path — rather than guessing, isolating four independent, real bugs one at a time.
- **DiffDrive angular odometry miscalibration**: the map produced by SLAM was severely smeared, with ghost walls fanning out from turning points. TF chain, bridge configuration, and scan data all checked out individually, so the cause wasn't obvious. Traced to the `DiffDrive` plugin's `wheel_separation` parameter: the value tuned for ROS1's skid-steer plugin (0.45) did not transfer to Gazebo Sim's genuinely different differential-drive kinematic model, causing reported rotation to exceed real rotation by roughly 50%. Diagnosed by commanding a known angular velocity for a fixed duration and directly comparing the resulting odometry-reported yaw against Gazebo's actual model pose. Empirically recalibrated `wheel_separation` to 0.68 (verified to within ~1% error), which fully resolved the smearing.
- **Nav2 base-frame mismatch**: body1 is rotated 90° from the robot's real forward axis, so Nav2 (which assumes +X forward) showed the robot in RViz2 rotated against Gazebo. Switched the Nav2 base frame to dummy_root (true +X forward) and set the AMCL initial pose from a measured map → dummy_root transform instead of the spawn coordinates.
- **Nav2 lifecycle bringup abort**: costmaps failed to activate because AMCL had no pose estimate before the bringup timeout; fixed with set_initial_pose: true and a measured initial pose.
- **Controller performance**: MPPI was too heavy for the setup (missed control-loop rate, robot barely moved); switched to DWB, which restored usable speed.
- **Map display QoS**: RViz2 showed "No map received" because the map topic is TRANSIENT_LOCAL while the display defaulted to volatile durability; matched the display's durability setting.
- **Stereo cloud never reached the costmap**: the costmap showed no stereo marks although the configuration was correct. Isolated step by step: a test cloud with known positions was marked correctly (configuration and reading method fine), the stereo topic frame, TF chain and rate were verified, and counting messages per QoS profile showed that a best-effort subscriber receives only about 16 % of the large clouds. Fixed with a small filter node that receives the cloud reliably and republishes a band-filtered cloud.
- **Ghost obstacles from far stereo points**: false low points appeared at 2.9–3.0 m depth, where the depth error of the 0.06 m baseline is large; limiting the usable range to 0.6–1.5 m removed them in the open-view test.

## Roadmap

Core stack (drive, sensing, SLAM, Nav2 localization, planning and dynamic obstacle avoidance, stereo depth, stereo marks in the costmaps) ported and working in simulation. See commit history for detailed progress.
