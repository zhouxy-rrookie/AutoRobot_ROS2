# mid360

ROS 2 package for bringing up a Livox MID-360 and pairing it with the existing D435i package.

## What this package does

- Wraps `livox_ros_driver2` with project-local launch files.
- Provides a default MID-360 network config in `config/mid360.json`.
- Adds a combined launch file so the D435i and MID-360 can start together.
- Adds a combined MID-360 + FAST-LIO launch for LiDAR-inertial mapping.
- Adds a relocalization node that refines an RViz initial pose against a saved point cloud map.

## Prerequisites

- ROS 2 Humble
- `livox_ros_driver2` present in this workspace
- Livox SDK2 built and installed to either `/usr/local` or a custom prefix exported as `LIVOX_SDK2_PREFIX`
- Host NIC configured onto the same subnet as the MID-360

## Build from workspace root

Build Livox SDK2 into a local prefix if it is not already installed:

```bash
cmake -S src/Livox-SDK2 -B build/livox_sdk2 -DCMAKE_INSTALL_PREFIX=$PWD/livox_sdk2_install
cmake --build build/livox_sdk2 -j
cmake --install build/livox_sdk2
export LIVOX_SDK2_PREFIX=$PWD/livox_sdk2_install
export LD_LIBRARY_PATH=$LIVOX_SDK2_PREFIX/lib:$LD_LIBRARY_PATH
```

Then build the ROS packages:

```bash
export PATH="/usr/bin:$PATH"
colcon build --packages-select camera livox_ros_driver2 fastlio2 mid360 --cmake-args -DROS_EDITION=ROS2 -DHUMBLE_ROS=humble
source install/setup.bash
```

Clone the ROS 2 FAST-LIO package into the workspace before that first build:

```bash
git clone https://github.com/liangheming/FASTLIO2_ROS2.git src/FASTLIO2_ROS2
```

## Configure network

Edit `config/mid360.json` before first use:

- set `MID360.host_net_info.*_ip` to your host NIC IP
- set `lidar_configs[0].ip` to your lidar IP
- keep the default MID-360 port block unless you have a reason to change it

Typical defaults are host `192.168.1.5` and lidar `192.168.1.12`.

## Run

Start the lidar only:

```bash
ros2 launch mid360 mid360.launch.py
```

Start the lidar with RViz:

```bash
ros2 launch mid360 mid360_with_rviz.launch.py
```

If RViz opens but shows no point cloud, make sure the fixed frame matches the lidar `frame_id`.
The default launch file publishes `mid360_frame`, while the bundled Livox RViz profile uses `livox_frame`.
The quickest fix is:

```bash
ros2 launch mid360 mid360_with_rviz.launch.py frame_id:=livox_frame
```

or change `Global Options -> Fixed Frame` in RViz to `mid360_frame`.

Start the D435i and MID-360 together:

```bash
ros2 launch mid360 d435i_mid360.launch.py
```

Start the relocalization node against an existing map:

```bash
ros2 launch mid360 relocalization.launch.py map_path:=/absolute/path/to/map.pcd
```

Typical relocalization workflow:

1. Launch the lidar driver and the relocalization node.
2. In RViz, use the `2D Pose Estimate` tool to publish an approximate pose on `/initialpose`.
3. Trigger refinement:

```bash
ros2 service call /relocalize std_srvs/srv/Trigger {}
```

4. Read the single-shot relocalization result from `/relocalized_pose`.
5. If FAST-LIO odometry is running on `/fastlio2/lio_odom`, the node also computes `map -> odom` and continuously publishes the realtime global pose on `/global_pose`.

For realtime global position after relocalization:

```bash
ros2 run tf2_ros tf2_echo map mid360_frame
ros2 topic echo /global_pose
```

If you want a compact terminal output with only `x y z yaw`:

```bash
ros2 run mid360 mid360_global_pose_cli
```

Recommended frame setup:

- FAST-LIO local frame: `odom`
- Global map frame: `map`
- LiDAR body frame: `mid360_frame`

Then the chain becomes:

```text
map -> odom -> mid360_frame
```

`FAST-LIO` keeps updating `odom -> mid360_frame`, while relocalization supplies the global correction `map -> odom`.

The current implementation supports `.pcd`, `.npy`, `.npz`, `.csv`, and `.txt` maps.
It performs local ICP refinement, so the initial pose should already be roughly correct.

Start MID-360 mapping with FAST-LIO:

```bash
ros2 launch mid360 mid360_fastlio.launch.py
```

Start FAST-LIO, relocalization, and RViz together:

```bash
ros2 launch mid360 mid360_global_localization.launch.py map_path:=/absolute/path/to/map.pcd
```

This launch starts the Livox driver in `CustomMsg` mode with `xfer_format:=1`, which FAST-LIO needs.

Save the current FAST-LIO map to a PCD file:

```bash
ros2 service call /fastlio2/save_map std_srvs/srv/Trigger {}
```

By default the map is written to `/tmp/mid360_fastlio_map.pcd`.
You can override it at launch time:

```bash
ros2 launch mid360 mid360_fastlio.launch.py save_map_path:=/absolute/path/to/map.pcd
```

If you want the map to be dumped automatically when FAST-LIO exits:

```bash
ros2 launch mid360 mid360_fastlio.launch.py save_map_on_shutdown:=true save_map_path:=/absolute/path/to/map.pcd
```

## Main launch arguments

- `config_file`: path to the MID-360 json config file
- `frame_id`: frame used by the published lidar messages
- `xfer_format`: `0` for Livox PointXYZRTL point cloud, `1` for custom Livox message
- `multi_topic`: `0` shared topic, `1` per-device topic
- `publish_freq`: driver publish frequency
- `bd_code`: optional broadcast code filter

FAST-LIO mapping launch arguments:

- `fastlio_config`: FAST-LIO yaml config path, default `config/fastlio_mid360.yaml`
- `save_map_path`: target PCD output path for `/fastlio2/save_map`
- `save_map_on_shutdown`: save the map automatically when the node exits
- `save_map_service`: service name for map export, default `/fastlio2/save_map`

Relocalization launch arguments:

- `map_path`: absolute path to the saved point cloud map
- `scan_topic`: live `sensor_msgs/PointCloud2` topic to align, default `/livox/lidar`
- `initial_pose_topic`: pose guess topic, default `/initialpose`
- `service_name`: trigger service name, default `/relocalize`
- `pose_topic`: output pose topic, default `/relocalized_pose`
- `map_frame`: fixed world frame for the result, default `map`
- `global_pose_topic`: continuously updated global pose topic, default `/global_pose`
- `odom_frame`: local odometry frame from FAST-LIO, default `odom`
- `lidar_frame`: child frame for published TF, default `mid360_frame`
- `odom_topic`: realtime odometry input, default `/fastlio2/lio_odom`
- `map_crop_radius`: local map crop radius around the initial guess in meters
- `fitness_threshold`: minimum accepted match ratio
- `max_correspondence_distance`: ICP match distance limit in meters

## Verify bringup

```bash
ros2 node list | grep livox
ros2 topic list | grep livox
ros2 topic echo /livox/imu --once
ros2 topic echo /livox/lidar --once
```

If the shared library is not found at runtime, make sure `LD_LIBRARY_PATH` includes the Livox SDK2 `lib` directory.

If `colcon build` fails with `No module named catkin_pkg`, your shell is probably picking Conda Python first.
Run this before building:

```bash
export PATH="/usr/bin:$PATH"
```
