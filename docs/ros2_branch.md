# ROS 2 maintenance branch

Maintain ROS 2 integration changes on `ros2` in
[KevinLADLee/odin_ros_driver](https://github.com/KevinLADLee/odin_ros_driver/tree/ros2).
This branch starts from release 0.14.4 (`f51051f`). `origin` is this repository;
`upstream` remains the manufacturer repository for reference. Pull and push the
tracking `origin/ros2` branch. Merge future `origin/main` releases into `ros2`
and verify ROS 2 builds before pushing; do not reset the maintenance branch.

## Frame names

ROS 2 uses `frame_prefix:=odin1_` by default. This prefixes TF parents and
children, IMU, point clouds, odometry, markers and image frame IDs together.
Topic names remain `/odin1/...`. The prefix is read-only after startup so a
running driver cannot split its frame tree by changing this parameter.
Prefixes accept letters, digits and underscores. Empty prefixes recover the
legacy ROS 2 frame IDs; ROS 1 retains its unprefixed IDs.

| Frame | Meaning |
| --- | --- |
| `odin1_odom` | SDK local odometry reference; not the whole robot's `odom` |
| `odin1_imu` | Odin IMU pose reported by `/odin1/odometry` and `odometry_highfreq` |
| `odin1_lidar` | Raw and rendered cloud frame, after the driver's existing axis conversion |
| `odin1_camera_0` | SDK RGB camera frame; used by RGB, compressed, undistorted and reprojected images |
| `odin1_map` | SDK map frame when its map transform is published |

The SDK TF topology and numerical transforms are preserved:

```text
odin1_odom
  ├── odin1_imu -> odin1_lidar
  ├── odin1_camera_0
  └── odin1_map (when published)
```

`send_odom_baselink_tf` is a legacy option name: it controls the SDK's
`odin1_odom -> odin1_imu` path, not a transform to the robot's `base_link`.
The grayscale DTOF image is associated with `odin1_lidar`. Completed depth
images use the RGB camera frame, while completed depth clouds remain in the
lidar frame. `/odin1/wiwc` still uses Odometry as a container for extrinsic
matrices in covariance arrays; it is not a robot pose estimate.

The A2W package owns the installation transform. It connects
`odin1_lidar -> base_footprint` with the inverse configured mount, then the
URDF owns `base_footprint -> base_link -> front_lidar_link` and robot joints.
Do not add a second parent for any of these frames. Changing frame names
does not estimate or change the installation extrinsics.

## Build and launch

From the Odin workspace (the parent of `src`):

```bash
source /opt/ros/humble/setup.bash
colcon build --build-base build_ros2_dev --packages-select odin_ros_driver \
  --symlink-install --cmake-args -DBUILD_SYSTEM=ROS2
source install/setup.bash
ros2 launch odin_ros_driver odin1_ros2.launch.py use_rviz:=false
```

Standalone RViz uses `odin1_odom`. The default RViz file adapts to a custom
`frame_prefix`; an explicitly supplied `rviz_config` is used verbatim.
Integrated A2W launch uses `odin_frame_prefix:=odin1_` and a shared RViz with
`base_link` as its fixed frame. Restart the driver and its TF bridge together
after updating; old running processes retain their original frame names.

After building, run the publisher smoke test from the workspace:

```bash
python3 src/odin_ros_driver/tests/run_ros2_frame_smoke.py build_ros2_dev/odin_ros_driver
```

It feeds synthetic IMU, odometry, cloud and RGB packets into the real publisher,
checks TF/header agreement and unchanged coordinates for default, custom and
empty prefixes, and verifies the prefix cannot change at runtime. It uses only
loopback communication on ROS domain 231 and never opens the SDK device.
