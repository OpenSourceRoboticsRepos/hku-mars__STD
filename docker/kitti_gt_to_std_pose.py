#!/usr/bin/env python3
"""Convert KITTI odometry ground truth (camera-0 frame, 3x4 per line) into the pose file STD's
place_recognition_kitti expects: "timestamp x y z qx qy qz qw" of the Velodyne in the world frame,
T_w_velo(i) = Tr^-1 * P_i * Tr  with Tr = velo->cam0 from calib.txt.

  kitti_gt_to_std_pose.py <seq_dir with calib.txt,times.txt> <poses/SS.txt> <out.txt>
"""
import sys
import numpy as np

seq_dir, gt, out = sys.argv[1:4]
Tr = np.eye(4)
for line in open(seq_dir + '/calib.txt'):
    if line.startswith('Tr:'):
        Tr[:3, :] = np.array(line.split()[1:], float).reshape(3, 4)
times = np.loadtxt(seq_dir + '/times.txt')
P = np.loadtxt(gt).reshape(-1, 3, 4)
Tri = np.linalg.inv(Tr)


def quat(R):  # (x, y, z, w)
    w = np.sqrt(max(0.0, 1 + R[0, 0] + R[1, 1] + R[2, 2])) / 2
    x = np.sqrt(max(0.0, 1 + R[0, 0] - R[1, 1] - R[2, 2])) / 2
    y = np.sqrt(max(0.0, 1 - R[0, 0] + R[1, 1] - R[2, 2])) / 2
    z = np.sqrt(max(0.0, 1 - R[0, 0] - R[1, 1] + R[2, 2])) / 2
    x = np.copysign(x, R[2, 1] - R[1, 2]); y = np.copysign(y, R[0, 2] - R[2, 0]); z = np.copysign(z, R[1, 0] - R[0, 1])
    q = np.array([x, y, z, w]); return q / np.linalg.norm(q)


with open(out, 'w') as f:
    for t, p in zip(times, P):
        T = np.eye(4); T[:3, :] = p
        V = Tri @ T @ Tr
        q = quat(V[:3, :3])
        f.write('%.6f %.6f %.6f %.6f %.9f %.9f %.9f %.9f\n' % ((t,) + tuple(V[:3, 3]) + tuple(q)))
print('wrote %d poses to %s' % (len(P), out))
