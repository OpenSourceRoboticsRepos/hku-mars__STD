#!/bin/bash
# Headless STD KITTI place-recognition demo: for each sequence in $SEQS, convert the KITTI GT poses into STD's
# pose format, run the upstream place_recognition_kitti node (roscore on $ROS_PORT, no rviz) with icp_threshold 0,
# and evaluate loop detection with eval_std.py. Expects /data/dataset/sequences/SS/{velodyne,calib.txt,times.txt}
# and /data/dataset/poses/SS.txt. Outputs in /data/out/.
set -o pipefail
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
SEQS=${SEQS:-00}
ROS_PORT=${ROS_PORT:-11634}
GT_DIST=${GT_DIST:-20}
THRESH=${THRESH:-0.4}
MAX_SCANS=${MAX_SCANS:-0}
D=/data/dataset
OUT=/data/out; mkdir -p $OUT
export ROS_MASTER_URI=http://localhost:$ROS_PORT ROS_HOME=/tmp/roshome
roscore -p $ROS_PORT > /tmp/roscore.log 2>&1 &
RC=$!
for i in $(seq 30); do rostopic list > /dev/null 2>&1 && break; sleep 1; done
status=0
for s in $SEQS; do
  if [ ! -d $D/sequences/$s/velodyne ] || [ ! -f $D/poses/$s.txt ]; then
    echo "[demo] seq $s: data missing under $D (see docker/fetch_kitti_seq.py)"; status=1; continue
  fi
  python3 /root/demo/kitti_gt_to_std_pose.py $D/sequences/$s $D/poses/$s.txt $OUT/pose_$s.txt || { status=1; continue; }
  lidar=$D/sequences/$s/velodyne/
  if [ "$MAX_SCANS" -gt 0 ]; then   # only the first N scans: symlink them into a temp dir
    lidar=/tmp/velo_$s/; mkdir -p $lidar
    for f in $(ls $D/sequences/$s/velodyne | head -n $MAX_SCANS); do ln -sf $D/sequences/$s/velodyne/$f $lidar/$f; done
  fi
  n=$(ls $lidar | wc -l)
  echo "[demo] seq $s: $n scans, running place_recognition_kitti (load: $(cut -d' ' -f1-3 /proc/loadavg))"
  t0=$(date +%s)
  roslaunch --port $ROS_PORT /root/demo/std_kitti_headless.launch lidar_path:=$lidar pose_path:=$OUT/pose_$s.txt \
      icp_threshold:=0.0 > $OUT/std_$s.log 2>&1
  t1=$(date +%s)
  grep -E "Total key frame|Mean time" $OUT/std_$s.log | sed "s/^/[demo] seq $s: /"
  echo "[demo] seq $s: node finished in $((t1-t0)) s (load: $(cut -d' ' -f1-3 /proc/loadavg))"
  python3 /root/demo/eval_std.py $OUT/std_$s.log $OUT/pose_$s.txt --dist $GT_DIST --thresh $THRESH --name $s || status=1
  if [ "${SKIP_SC:-0}" != 1 ]; then   # Scan Context baseline on the same keyframes (single scan per keyframe)
    nkf=$(grep -oP 'Total key frame number:\K[0-9]+' $OUT/std_$s.log)
    python3 /root/demo/scan_context_kf.py $lidar $nkf $OUT/sc_$s.log 50 && \
      python3 /root/demo/eval_std.py $OUT/sc_$s.log $OUT/pose_$s.txt --dist $GT_DIST --thresh 0.6 --name "$s ScanContext-50" \
      | grep -v "at default"
  fi
done
kill $RC; wait $RC 2>/dev/null
if [ $status -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $status
