# camera

ROS 2 package for bringing up an Intel RealSense D435i.

## What this package does

- Wraps the `realsense2_camera` driver with a project-local launch file.
- Provides a default D435i parameter file with color, depth, IMU, TF, and sync options.
- Gives you a clean starting point for later calibration, topic remapping, point cloud publishing, or TF integration.

## Prerequisites

- ROS 2 Humble
- `realsense2_camera` installed in the same ROS environment
- Intel RealSense SDK and device permissions set up on the machine

## Build from workspace root

```bash
colcon build --packages-select camera
source install/setup.bash
```

## Run

```bash
ros2 launch camera d435i.launch.py
```

Launch the camera together with RViz:

```bash
ros2 launch camera d435i_with_rviz.launch.py
```

## Common launch examples

Single camera with explicit serial number:

```bash
ros2 launch camera d435i.launch.py serial_no:=<device_serial>
```

Enable point cloud and keep aligned depth:

```bash
ros2 launch camera d435i.launch.py enable_pointcloud:=true align_depth:=true
```

Change stream profiles:

```bash
ros2 launch camera d435i.launch.py depth_profile:=848x480x30 color_profile:=1280x720x30
```

Namespace the camera for multi-sensor setups:

```bash
ros2 launch camera d435i.launch.py camera_namespace:=front camera_name:=d435i_front
```

## Main launch arguments

- `serial_no`: bind to a specific device
- `camera_name`: node and frame prefix root
- `camera_namespace`: ROS namespace for multi-camera deployments
- `enable_color`, `enable_depth`, `enable_gyro`, `enable_accel`: stream switches
- `enable_pointcloud`: enable point cloud output
- `align_depth`: align depth to color stream
- `enable_sync`: synchronize enabled streams when supported
- `publish_tf`, `tf_publish_rate`: TF publication control
- `depth_profile`, `color_profile`: stream resolution and FPS
- `gyro_fps`, `accel_fps`: IMU output rate, D435i commonly uses `200` and `63`
- `clip_distance`: max depth range in meters, `0.0` keeps default behavior

## Bringup checklist

Use this order when you first connect a D435i.

1. Confirm the camera is detected by the system:

```bash
rs-enumerate-devices
```

2. Build and source the workspace:

```bash
colcon build --packages-select camera
source install/setup.bash
```

3. Start the driver:

```bash
ros2 launch camera d435i.launch.py
```

4. Check that the node is running:

```bash
ros2 node list | grep realsense
```

5. Check that the main topics exist:

```bash
ros2 topic list | grep d435i
```

You should typically see topics similar to these:

- `/d435i/color/image_raw`
- `/d435i/color/camera_info`
- `/d435i/depth/image_rect_raw`
- `/d435i/depth/color/points` when point cloud is enabled
- `/d435i/imu`

6. Verify image streams are publishing:

```bash
ros2 topic hz /d435i/color/image_raw
ros2 topic hz /d435i/depth/image_rect_raw
```

7. Verify IMU output:

```bash
ros2 topic echo /d435i/imu --once
```

8. Verify TF frames are present:

```bash
ros2 run tf2_ros tf2_echo d435i_link d435i_color_frame
```

9. Open RViz for visual confirmation:

```bash
ros2 launch camera d435i_with_rviz.launch.py
```

## RViz view

The included RViz profile is set up for:

- RGB image preview
- depth image preview
- point cloud display on `/d435i/depth/color/points`
- TF tree visualization

If you change `camera_name` or `camera_namespace`, you may need to update RViz topics accordingly.

## Files

- `launch/d435i.launch.py`: launch entry for the D435i driver
- `launch/d435i_with_rviz.launch.py`: launch camera and RViz together
- `config/d435i.yaml`: default D435i parameters
- `rviz/d435i.rviz`: default RViz visualization profile
