# CLAUDE.md

## What this is

VoxelMap++ (RAL 2024, "VoxelMap++: Mergeable Voxel Mapping Method for Online LiDAR(-Inertial) Odometry").
It is a LiDAR(-inertial) odometry built on VoxelMap (hku-mars) and FAST-LIO's iterated EKF. Each voxel holds
a plane in a 3-DOF form (`a x + b y + z + d = 0`, least squares fitted from cached point sums, so it
updates incrementally). Converged coplanar voxel planes are merged with union-find into larger "father"
planes, and scan-to-map registration uses the merged plane and its covariance.

## Layout

- `src/voxelMapping.cpp`: the single ROS 1 node `voxel_mapping_plus_odom` (parameter loading, callbacks,
  IEKF loop, KITTI-format trajectory logging with `Result/write_kitti_log`).
- `include/voxelmapplus_util.hpp`: voxel hash map, 3-DOF plane fitting and covariance, union-find
  merging, point-to-plane matching.
- `src/IMU_Processing.hpp`: IMU propagation and undistortion (FAST-LIO style); with `imu/imu_en: false`
  a constant-velocity prior is used.
- `src/preprocess.{h,cpp}`: input handlers. `lidar_type` 1 = Livox `CustomMsg`, 2 = Velodyne
  `PointCloud2` (x,y,z,intensity,time,ring; HDL-64/KITTI scan-angle model), 3 = L515.
- `config/velodyne.yaml` (despite the name: Livox HAP + ZED2 IMU, the authors' own data), `config/l515.yaml`.
- `launch/mapping_velodyne.launch` (opens RViz unless `rviz:=false`).
- `paper/`, `doc/`, `supply/`: paper and supplementary PDFs. No tests, no sample data.

## Build (native)

ROS 1 Noetic catkin workspace; needs PCL, Eigen, Ceres, OpenCV/cv_bridge, OpenSSL headers and
`livox_ros_driver` (only its message headers are used). `catkin_make` builds `voxel_mapping_plus_odom`.

## Docker (replication)

- `Dockerfile`: `ros:noetic-ros-base-focal`, `livox_ros_driver` replaced by the message-only package
  `docker/livox_ros_driver_stub`; builds with `catkin_make -j3`; runs as the non-root user `demo`.
- The public release needs an IMU. With `imu/imu_en: false` the node prints "此版本only_propag暂停使用"
  ("only_propag is disabled in this version") and exits, so LiDAR-only data (KITTI odometry) cannot be used.
- `docker/demo/run_demo.sh` (default CMD): downloads NCLT 2012-02-02 from the public S3 bucket into
  `/data/nclt` (ground truth CSV, MS25 IMU log, first 250 MB of the Velodyne stream = 254 s), converts it
  to a bag (`nclt_to_bag.py`, 2 m blind), runs the node headless (`mapping_nclt_demo.launch`,
  `velodyne_nclt_demo.yaml`: upstream mapping parameters except `voxel_size` 1.0, NCLT extrinsic), records
  `/aft_mapped_to_init` (`odom_to_tum.py`; the bag is played with `--clock` because the node stamps odometry
  with `ros::Time::now()`) and computes the ATE (`eval_nclt.py`). Ends with `[demo] RESULT: PASS|FAIL`.
- `docker/demo/run_avia.sh <bag>`: optional Livox path (`livox_avia_demo.yaml`, upstream parameters) on a
  Livox Avia bag; reports the end-to-end distance.

```
docker build --progress=plain -t osrr/uestc-icsp__voxelmapplus_public:demo .
docker run --rm --name osrr_voxelmapplus -e ROS_DOMAIN_ID=49 --user "$(id -u):$(id -g)" \
    -v <cache>:/data -v <results>:/results osrr/uestc-icsp__voxelmapplus_public:demo
```

Env: `RATE` (bag rate, 1.0), `ROS_PORT` (11549), `ATE_MAX` (2.0 m), `CONFIG` (node yaml).

Sensitivity: on NCLT the upstream `voxel_size` 0.5 (and 2.0) diverges after ~110 s; 1.0 gives 1.39 m ATE.
The paper's benchmark (M2DGR, 20-77 GB bags per sequence on OneDrive) and the authors' Livox HAP data
(Baidu Pan) are not used.
