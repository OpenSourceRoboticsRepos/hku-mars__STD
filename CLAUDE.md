# CLAUDE.md

## What this is

STD (Stable Triangle Descriptor, Yuan et al., ICRA 2023): a global descriptor for 3D LiDAR place recognition.
Accumulated keyframe clouds (10 scans for KITTI) are voxelized, planes are detected, key points are extracted by
projecting boundary voxels onto planes, and triplets of nearby key points form triangle descriptors (sorted side
lengths + vertex normals/attached info). Descriptors are stored in a hash table keyed by quantized side lengths;
loop search votes for candidate keyframes, then verifies each candidate by estimating a 6-DoF transform from
the matched triangles and checking plane coincidence (score = `icp_threshold` comparison). ROS 1 C++ package
`std_detector`, no learning.

## Build

ROS 1 (Melodic/Noetic) catkin package. Dependencies: PCL, Eigen, OpenCV, **Ceres >= 2.1**, GTSAM 4.0.x
(only for `pgo_demo` / `online_demo`), OpenMP.

```
cd ~/catkin_ws/src && git clone https://github.com/hku-mars/STD.git && cd .. && catkin_make -DCMAKE_BUILD_TYPE=Release
```

## Run

- `roslaunch std_detector demo_kitti.launch` — Example 1: KITTI place recognition. Edit `lidar_path`
  (`.../sequences/00/velodyne/`) and `pose_path` (file with `timestamp x y z qx qy qz qw` per scan, LiDAR frame)
  in the launch file. Prints `[Loop Detection] triggle loop: <query>--<match>, score:<s>` and per-keyframe
  `[Time]` lines; ends with the mean times.
- `demo_livox.launch` (rosbag with `/cloud_undistort` + poses), `demo_pgo.launch` (KITTI loop closure + GTSAM
  pose graph), `demo_online.launch` (with FAST-LIO2). All open rviz by default.

## Architecture

- `include/STDesc.h`, `src/STDesc.cpp`: `ConfigSetting`, `read_parameters` (ROS params), `load_pose_with_time`,
  `STDescManager` (`GenerateSTDescs`, `SearchLoop` = `candidate_selector` + `candidate_verify`, `AddSTDescs`,
  plane geometric ICP), helpers (`down_sampling_voxel`, publishing).
- `demo/place_recognition_kitti.cpp`: reads `%06d.bin` scans, transforms them by the given poses, accumulates
  `sub_frame_num` scans per keyframe, runs extract -> search -> add per keyframe.
- `config/config_*.yaml`: parameters (KITTI: ds 0.25 m, voxel 2 m, `skip_near_num` 50 keyframes,
  `icp_threshold` 0.4).
- Upstream examples' data/poses are on OneDrive (login-gated links); the code itself does no odometry.

## Docker (replication)

- `Dockerfile`: `ros:noetic-ros-base-focal` + apt PCL/OpenCV + GTSAM 4.0.3 (borglab PPA) + Ceres 2.1.0 from
  source; builds the package (the CMake `MP_PROC_NUM` quoting is fixed and capped at 3 threads in the image copy).
- `docker/fetch_kitti_seq.py`: fetches one KITTI odometry sequence (velodyne, calib, times, GT poses) from
  KITTI's S3 zips with HTTP range requests (`pip install remotezip`); resumable.
- `docker/kitti_gt_to_std_pose.py`: KITTI camera-frame GT -> STD pose file (LiDAR frame, `Tr^-1 P Tr`).
- `docker/std_kitti_headless.launch`: the KITTI demo without rviz, paths/threshold as args.
- `docker/eval_std.py`: precision/recall, F1max, recall@100%P, timing from the node log (20 m GT rule).
- `docker/run_demo.sh` (default CMD): roscore on port 11634, runs each sequence in `$SEQS`, prints
  `[demo] RESULT: PASS|FAIL`.

```
docker build --progress=plain -t osrr/hku-mars__std:demo .
python3 docker/fetch_kitti_seq.py 00 <data>
docker run --rm --cpus=3 --name osrr_std -e ROS_DOMAIN_ID=334 -e SEQS=00 -v <data>:/data osrr/hku-mars__std:demo
```
