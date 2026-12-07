#!/usr/bin/env python3
"""Scan Context baseline (Kim & Kim, IROS 2018; Python re-implementation, 20 rings x 60 sectors, 80 m,
max height bin, ring-key kd-tree style prefilter with NUM_CAND candidates, column-shift cosine distance) on the
same keyframes as STD's place_recognition_kitti: keyframe k is represented by the single scan 10(k+1), queried
against keyframes j with k - j > 50. Writes lines in the node's log format so eval_std.py scores both alike.

  scan_context_kf.py <velodyne_dir> <num_keyframes> <out_log> [num_cand=50]
"""
import sys, time
import numpy as np

RINGS, SECTORS, MAX_R, LIDAR_H, SUB, SKIP = 20, 60, 80.0, 2.0, 10, 50


def make_sc(path):
    p = np.fromfile(path, dtype=np.float32).reshape(-1, 4)
    x, y, z = p[:, 0], p[:, 1], p[:, 2] + LIDAR_H
    r = np.hypot(x, y)
    m = (r < MAX_R) & (r > 0)
    x, y, z, r = x[m], y[m], z[m], r[m]
    ang = (np.degrees(np.arctan2(y, x)) + 360.0) % 360.0
    ri = np.minimum((r / MAX_R * RINGS).astype(int), RINGS - 1)
    si = np.minimum((ang / 360.0 * SECTORS).astype(int), SECTORS - 1)
    sc = np.zeros((RINGS, SECTORS))
    np.maximum.at(sc, (ri, si), np.maximum(z, 0.0))
    return sc


def sc_dist(a, B):
    """a: (R,S); B: (N,R,S) -> min over shifts of mean column cosine distance, per candidate."""
    na = np.linalg.norm(a, axis=0)
    best = np.full(len(B), 1.0)
    for s in range(SECTORS):
        Bs = np.roll(B, s, axis=2)
        nb = np.linalg.norm(Bs, axis=1)
        valid = (na[None] > 0) & (nb > 0)
        cos = np.where(valid, (a[None] * Bs).sum(1) / np.maximum(na[None] * nb, 1e-12), 0)
        cnt = valid.sum(1)
        d = np.where(cnt > 0, 1.0 - cos.sum(1) / np.maximum(cnt, 1), 1.0)
        best = np.minimum(best, d)
    return best


vdir, nkf, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
ncand = int(sys.argv[4]) if len(sys.argv) > 4 else 50
scs, keys = [], []
with open(out, 'w') as f:
    for k in range(nkf):
        t0 = time.time()
        sc = make_sc('%s/%06d.bin' % (vdir, SUB * (k + 1)))
        key = sc.mean(1)
        t1 = time.time()
        if k > SKIP:
            K = np.array(keys[:k - SKIP])
            cand = np.argsort(np.linalg.norm(K - key, axis=1))[:ncand]
            d = sc_dist(sc, np.array([scs[c] for c in cand]))
            b = int(np.argmin(d))
            f.write('[Loop Detection] triggle loop: %d--%d, score:%f\n' % (k, cand[b], 1.0 - d[b]))
        t2 = time.time()
        scs.append(sc); keys.append(key)
        f.write('[Time] descriptor extraction: %fms, query: %fms, update map:0ms\n' % ((t1 - t0) * 1e3, (t2 - t1) * 1e3))
    f.write('Total key frame number:%d\n' % nkf)
print('[sc] %d keyframes done' % nkf)
