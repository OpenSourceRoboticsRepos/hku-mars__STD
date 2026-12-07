# STD: Stable Triangle Descriptor for 3D place recognition (ICRA 2023), headless replication image.
#
# ROS 1 Noetic / Ubuntu 20.04 (one of the authors' tested setups), PCL 1.10, Eigen 3.3.7,
# Ceres 2.1.0 (built from source: focal ships 1.14, the README asks for >= 2.1),
# GTSAM 4.0.3 (borglab release PPA; only needed by pgo_demo / online_demo). CPU only.
#
# Build (from the repo root):
#   docker build --progress=plain -t osrr/hku-mars__std:demo .
#
# Data: a KITTI odometry sequence laid out as <data>/dataset/sequences/SS/{velodyne/*.bin,times.txt,calib.txt}
# and <data>/dataset/poses/SS.txt (docker/fetch_kitti_seq.py fetches one sequence from KITTI's S3 zips with HTTP
# range requests). docker/kitti_gt_to_std_pose.py converts the camera-frame ground truth to the
# "time x y z qx qy qz qw" LiDAR-frame pose file the demo needs.
#
# Run (headless, no rviz; roscore on port 11634; runs the upstream place_recognition_kitti node on each sequence
# with icp_threshold lowered to 0 so every keyframe reports its best candidate and score, then computes
# precision/recall/F1/recall@100%P against the ground-truth poses (20 m rule from the paper) and prints
# "[demo] RESULT: PASS|FAIL"):
#   docker run --rm --cpus=3 --name osrr_std -e ROS_DOMAIN_ID=334 -e SEQS="00" -v <data>:/data osrr/hku-mars__std:demo
# Options: -e MAX_SCANS=N (only the first N scans), -e ROS_PORT=11634, -e GT_DIST=20, -e THRESH=0.4 (operating point).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git wget ca-certificates software-properties-common \
        libeigen3-dev libgoogle-glog-dev libgflags-dev libatlas-base-dev libsuitesparse-dev \
        libpcl-dev libopencv-dev libboost-all-dev libtbb-dev python3-numpy \
        ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-cv-bridge \
        ros-noetic-tf ros-noetic-tf-conversions ros-noetic-nav-msgs ros-noetic-visualization-msgs \
        ros-noetic-roslaunch ros-noetic-rosbag \
    && add-apt-repository -y ppa:borglab/gtsam-release-4.0 \
    && apt-get update && apt-get install -y --no-install-recommends libgtsam-dev libgtsam-unstable-dev \
    && rm -rf /var/lib/apt/lists/*

# Ceres >= 2.1 (focal ships 1.14)
RUN git clone --depth 1 -b 2.1.0 https://github.com/ceres-solver/ceres-solver.git /tmp/ceres \
    && cmake -S /tmp/ceres -B /tmp/ceres/build -DBUILD_TESTING=OFF -DBUILD_EXAMPLES=OFF -DBUILD_BENCHMARKS=OFF \
    && make -C /tmp/ceres/build -j3 install && rm -rf /tmp/ceres

COPY CMakeLists.txt package.xml /root/catkin_ws/src/STD/
COPY include /root/catkin_ws/src/STD/include
COPY src /root/catkin_ws/src/STD/src
COPY demo /root/catkin_ws/src/STD/demo
COPY config /root/catkin_ws/src/STD/config
COPY launch /root/catkin_ws/src/STD/launch
COPY rviz_cfg /root/catkin_ws/src/STD/rviz_cfg
# The upstream CMakeLists passes -DMP_PROC_NUM="N" (a string) on 4-5 core machines: unquote it (image copy only).
# MP_PROC_NUM is the OpenMP thread count of the candidate selector/verifier; capped at 3 for this shared host.
RUN cd /root/catkin_ws/src/STD \
    && sed -i 's/-DMP_PROC_NUM="${PROC_NUM}"/-DMP_PROC_NUM=${PROC_NUM}/; s/-DMP_PROC_NUM=4)/-DMP_PROC_NUM=3)/' CMakeLists.txt \
    && source /opt/ros/noetic/setup.bash && cd /root/catkin_ws \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j3 \
    && ls -la devel/lib/std_detector/

ENV LD_LIBRARY_PATH=/usr/local/lib:/opt/ros/noetic/lib
COPY docker /root/demo
RUN chmod +x /root/demo/*.sh /root/demo/*.py
WORKDIR /root/catkin_ws
CMD ["/root/demo/run_demo.sh"]
