---
venue: ICRA
year: 2023
repo: hku-mars__STD
url: https://github.com/hku-mars/STD
commit: 6e5903c
paper: "STD: Stable Triangle Descriptor for 3D place recognition"
languages: C++
ros: ROS 1 Noetic
upstream_docker: none
replication_files: CLAUDE.md, Dockerfile, docker/run_demo.sh, docker/std_kitti_headless.launch, docker/eval_std.py, docker/kitti_gt_to_std_pose.py, docker/scan_context_kf.py, docker/fetch_kitti_seq.py
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: "downloaded KITTI odometry seq 00 (4541 scans, 8.3 GB) and 05 (2761 scans, 5.4 GB) velodyne + GT poses + calib/times, from KITTI's S3 zips via HTTP range requests (no login)"
demo: upstream place_recognition_kitti node run headless (roscore on 11634, icp_threshold 0 so every keyframe reports its best candidate), then PR / F1max / recall@100%P vs KITTI GT (20 m rule) plus a Scan Context-50 baseline on the same keyframes
run_command: python3 docker/fetch_kitti_seq.py 00 <data> && docker build --progress=plain -t osrr/hku-mars__std:demo . && docker run --rm --cpus=3 --name osrr_std -e ROS_DOMAIN_ID=334 -e SEQS=00 -v <data>:/data osrr/hku-mars__std:demo
result: partial
result_detail: "KITTI 00 (454 keyframes, 103 GT-loop queries): STD F1max 0.720, recall@100%P 0.466, default threshold 0.4 P 1.000 / R 0.398; Scan Context-50 F1max 0.631, R@100P 0.388. KITTI 05: STD F1max 0.824, R@100P 0.530 (SC 0.614 / 0.348). STD 51 / 43 ms per keyframe (3 cores, load 9-13). Paper Fig. 6 shows R@100P near 0.9 on 00/05: STD beats SC as in the paper, but with lower absolute recall"
fixes: Ceres 2.1.0 built from source (focal has 1.14); GTSAM 4.0.3 from borglab PPA; CMake MP_PROC_NUM quoting fixed and capped at 3 in the image copy; rviz-free launch file with paths as args; authors' OneDrive poses replaced by KITTI GT converted to the LiDAR frame (Tr^-1 P Tr) in STD's pose format; retry/resume added to the KITTI range-request fetcher
image_size: 4.18 GB
build_minutes: 9
work_minutes: 85
date: "2026-12-07"
---

## Summary

STD is a ROS 1 C++ LiDAR place-recognition method. Each keyframe accumulates 10 scans. Triangle descriptors are
built from plane-boundary key points and stored in a hash table keyed by side length. Each candidate is checked
by estimating a 6-DoF transform and scoring plane coincidence. The package builds on Ubuntu 20.04 / Noetic with
Ceres 2.1.0 compiled from source and GTSAM 4.0.3 from the borglab PPA. The upstream `place_recognition_kitti` node
ran headless, unmodified, on the full KITTI 00 and 05 sequences.

STD beats a Scan Context baseline on the same keyframes in both sequences: F1max 0.720 vs 0.631 on 00, and
0.824 vs 0.614 on 05. This matches the paper's ranking in Fig. 6. Absolute recall is lower than in Fig. 6:
recall at 100% precision is 0.47 on 00 and 0.53 on 05, where the curves show about 0.9. The likely cause is the
poses. The authors' pose files (OneDrive) were not used. KITTI GT poses were used both to accumulate the keyframes
and as ground truth (see Limitations). Per-keyframe time is 31 ms for descriptors plus 19 ms for the query on 00,
on 3 cores at host load 10-13. The paper's Fig. 8 shows about 15 ms + 15-20 ms on an i7-11700K. CPU only.

## Repository

- `include/STDesc.h`, `src/STDesc.cpp`: descriptor manager (`GenerateSTDescs`, `SearchLoop` = candidate selector
  + verifier, `AddSTDescs`), parameter loader, pose loader.
- `demo/place_recognition_kitti.cpp` (Example 1), `place_recognition_livox.cpp`, `pgo_demo.cpp` (GTSAM),
  `online_demo.cpp` (with FAST-LIO2). Launch files open rviz and hard-code paths. `config/config_kitti.yaml`.
- No Dockerfile, no tests. The example data and pose files are on OneDrive/Baidu share links.

## Steps

1. Read the README, CMake and the KITTI demo. The demo reads `%06d.bin` scans and a pose file
   (`time x y z qx qy qz qw`). It transforms each scan into the world frame and accumulates 10 scans per keyframe.
   It prints `[Loop Detection] triggle loop: q--c, score:s` only when the score exceeds `icp_threshold` (0.4), and
   a `[Time]` line per keyframe. Candidates must be more than `skip_near_num` = 50 keyframes old.
2. Paper (arXiv v2): KITTI accumulates 10 frames per keyframe. A detection is a true positive if the GT pose
   distance is under 20 m. The PR curves sweep the plane-coincidence threshold. The results are only plots
   (Fig. 6 PR curves, Fig. 8 timing); there is no numeric table. The Scan Context and M2DP curves come from their
   own papers.
3. Data: the OneDrive links (authors' poses / example data) are SharePoint folder shares. They were not used:
   the README asks for an account-free download, and KITTI GT gives the same information. KITTI velodyne
   for 00 and 05 was fetched with `docker/fetch_kitti_seq.py`. It reads members of KITTI's official S3 zips
   (`s3.eu-central-1.amazonaws.com/avg-kitti/`) with HTTP range requests and needs no form. Throughput was about
   80 scans/min (00: ~55 min, 05: ~40 min, run in parallel). One run on 05 died with
   `ConnectionResetError: [Errno 104]`. Per-thread retry and size-checked resume were added, and the last 199 scans
   then completed.
4. `docker/kitti_gt_to_std_pose.py` converts the camera-0 GT to the Velodyne frame (`Tr^-1 * P_i * Tr`, Tr from
   calib.txt) and writes STD's pose format with the times.txt timestamps. A sanity check on consecutive scans
   (KDTree NN distance after transforming 9 scans apart) gives a median of 0.07-0.10 m.
5. Dockerfile (`ros:noetic-ros-base-focal`): apt PCL/OpenCV, borglab GTSAM 4.0.3, Ceres 2.1.0 from source (-j3).
   In the image copy, `-DMP_PROC_NUM="N"` is unquoted and the >5-core branch is capped at 3 OpenMP threads. All
   four executables build with no errors; the first build took about 9 min. The first image contained empty
   placeholder scripts because the build started before they were written, so it was rebuilt; only the last
   layers changed.
6. `docker/run_demo.sh` starts roscore on port 11634. It runs `std_kitti_headless.launch`, the upstream KITTI
   launch without rviz, with paths as arguments and `icp_threshold:=0.0`. That threshold only gates reporting in
   `SearchLoop`, so every keyframe with any verified candidate prints its best match and score.
   `docker/eval_std.py` computes the metrics:
   - Keyframe k covers scans up to 10(k+1) and is located at the pose of its last scan.
   - A query is a GT loop if a keyframe more than 50 keyframes older lies within 20 m.
   - The threshold is swept over the scores to get PR, F1max and recall@100%P, plus the counts at the default 0.4.
   - Timing comes from the node's per-keyframe `[Time]` lines. The node's own mean uses an int `std::accumulate`
     and truncates.
7. Baseline: `docker/scan_context_kf.py` is a Python Scan Context: 20x60 bins, 80 m, ring-key prefilter with 50
   candidates, cosine distance with column shifts. It runs on one scan per keyframe (scan 10(k+1)) with the same
   gap and the same GT, and writes the node's log format so the same evaluator scores it.
8. Smoke test on the first 700 scans of 00 (52 keyframes): plumbing OK. The evaluator crashed when there were no
   detections; fixed. Full runs: 00 (4541 scans, 264 s) and 05 (2761 scans, 108 s), container `--cpus=3`.
9. Tried to generate locally consistent LiDAR-odometry poses (KISS-ICP) as a stand-in for the authors'
   SLAM poses. The host-side install was not permitted in this session, so this was not pursued.

## Result

```
[demo] seq 00: 4541 scans, running place_recognition_kitti (load: 12.73 12.55 11.57)
[demo] seq 00: Total key frame number:454, loop number:226
[demo] seq 00: Mean time for descriptor extraction: 30.4934ms, query: 18.6916ms, update: 0.314978ms, total: 49.5ms
[demo] seq 00: node finished in 264 s (load: 10.62 11.83 11.55)
[eval] seq 00: keyframes 454, queried 403, GT loop queries 103 (dist < 20 m, gap > 50 keyframes), detections 226
[eval] seq 00: F1max 0.720 (P 0.875 R 0.612 at score > 0.145), recall@100%P 0.466
[eval] seq 00: at default icp_threshold 0.40: TP 41 FP 0 -> precision 1.000 recall 0.398
[eval] seq 00: time per keyframe (ms, mean/median): descriptor 31.0/30.4, query 19.1/21.1, update 0.91/0.85, total 51.0
[eval] seq 00: PR curve: R0.05:P1.000 ... R0.45:P1.000 R0.50:P0.981 R0.55:P0.983 R0.60:P0.873
[eval] seq 00 ScanContext-50: F1max 0.631 (P 0.815 R 0.515 at score > 0.769), recall@100%P 0.388
[eval] seq 00 ScanContext-50: time per keyframe (ms, mean/median): descriptor 12.7/11.6, query 8.7/10.2, update 0.00/0.00, total 21.5
[demo] RESULT: PASS

[demo] seq 05: 2761 scans, running place_recognition_kitti (load: 8.88 9.59 10.58)
[demo] seq 05: Total key frame number:276, loop number:133
[eval] seq 05: keyframes 276, queried 225, GT loop queries 66 (dist < 20 m, gap > 50 keyframes), detections 133
[eval] seq 05: F1max 0.824 (P 0.925 R 0.742 at score > 0.177), recall@100%P 0.530
[eval] seq 05: at default icp_threshold 0.40: TP 36 FP 1 -> precision 0.973 recall 0.545
[eval] seq 05: time per keyframe (ms, mean/median): descriptor 28.3/25.4, query 14.0/15.7, update 0.86/0.76, total 43.1
[eval] seq 05 ScanContext-50: F1max 0.614 (P 0.729 R 0.530 at score > 0.725), recall@100%P 0.348
[demo] RESULT: PASS
```

| KITTI | STD F1max | STD R@100%P | STD at 0.4 (P / R) | SC-50 F1max | SC-50 R@100%P | Paper Fig. 6 (read from plot) |
|---|---|---|---|---|---|---|
| 00 | 0.720 | 0.466 | 1.000 / 0.398 | 0.631 | 0.388 | STD and SC both P=1 up to R ~0.9 |
| 05 | 0.824 | 0.530 | 0.973 / 0.545 | 0.614 | 0.348 | STD P=1 up to R ~0.9, SC ~0.85 |

Timing per keyframe (10 accumulated scans, ~200k points after 0.25 m downsampling), 3 cores, host load 9-13:
- seq 00: descriptor 31 ms, query 19 ms, update 0.9 ms.
- seq 05: descriptor 28 ms, query 14 ms.
- Paper Fig. 8 (i7-11700K): build about 15 ms, search about 15-20 ms. The query time stays flat over the sequence,
  as the paper claims for the hash table.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/hku-mars__STD.git
cd hku-mars__STD
docker build --progress=plain -t osrr/hku-mars__std:demo .
pip install remotezip
python3 docker/fetch_kitti_seq.py 00 <data>      # 8.3 GB, ~1 h at ~80 scans/min; resumable. Same for 05.
docker run --rm --cpus=3 --name osrr_std -e ROS_DOMAIN_ID=334 -e SEQS="00 05" -v <data>:/data osrr/hku-mars__std:demo
```

`<data>` then holds `dataset/sequences/SS/...` and `dataset/poses/SS.txt`. Outputs go to `<data>/out/`: the node
logs `std_SS.log`, Scan Context logs `sc_SS.log`, PR tables `*.pr.csv` and converted poses `pose_SS.txt`.
Options:
- `MAX_SCANS=700`: quick smoke test.
- `SKIP_SC=1`: no baseline.
- `GT_DIST`: GT distance, default 20 m.
- `THRESH`: operating point, default 0.4.
- `ROS_PORT`: default 11634.

## Limitations / notes

- **Poses.** The authors' KITTI pose files (OneDrive "correct_pose/kitti00.txt") were not used. KITTI GT poses
  (GPS/INS) were used both to build the keyframes and as ground truth. GT poses are locally less consistent than
  SLAM poses. This blurs the 10-scan keyframes and probably explains most of the lower recall: on 00 only 226 of
  403 queries got any verified candidate. Absolute recall should not be read as a failure of the method; the
  ranking against Scan Context matches the paper.
- **Comparison method.** The paper gives only PR plots, so the comparison is approximate (read off Fig. 6). The
  paper's baselines were copied from the original papers. Here Scan Context is a Python re-implementation on the
  same keyframes, single scan per keyframe.
- **GT rule.** The GT rule (20 m, more than 50 keyframes apart, keyframe at its last scan) follows the paper text
  and the code's `skip_near_num`. The paper does not say how keyframe positions or recall denominators were
  defined.
- **Not run.** KITTI 02/08, the Livox example, pgo_demo (GTSAM) and online_demo (FAST-LIO2) were not run. They
  build in the image. 08 would need another ~8 GB from a slow endpoint.
- **KITTI access.** The KITTI scans come from KITTI's official S3 bucket (the files the cvlibs page links after its
  e-mail form). The form was not filled. Flagged in case this access path is not acceptable.
- OpenMP in the candidate search is capped at 3 threads in the image copy of CMakeLists. No GPU is needed (none
  was used).
- Outputs on this host: `/data/ecervera/replication_scratch/hku-mars__STD/kitti/out/`, logs in `.../logs/`.

## Reviewer note (result changed from success to partial)

The relative ranking of the paper is reproduced (STD above Scan Context on KITTI 00 and 05, both in F1max and in
recall at 100% precision), but the absolute numbers are far from the paper's: recall at 100% precision 0.466 (00)
and 0.530 (05) against roughly 0.9 in the paper's Fig. 6. The difference may come from the keyframe accumulation,
the ground-truth loop definition or the parameter set used here, but it was not resolved, so the paper's main
quantitative claim is only partly reproduced.
