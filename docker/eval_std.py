#!/usr/bin/env python3
"""Loop-detection precision/recall for STD's place_recognition_kitti output (run with icp_threshold 0, so every
queried keyframe reports its best candidate and score).

  eval_std.py <node log> <std pose file> [--sub 10] [--skip 50] [--dist 20] [--thresh 0.4] [--name 00]

Keyframe k holds scans up to 10(k+1) (first keyframe: scans 0..10); its position is the pose of its last scan.
A query k is a ground-truth loop if some keyframe j with k - j > skip_near_num (50, the same exclusion the code
uses) lies within --dist m (20 m, paper Sec. IV-A). A detection (k -> c, score s > t) is a true positive if
keyframes k and c are within --dist m. Precision = TP/(TP+FP), recall = TP/#GT-loop queries; t swept over all
scores. Also prints per-keyframe timing from the node's [Time] lines.
"""
import argparse, re, sys
import numpy as np

ap = argparse.ArgumentParser()
ap.add_argument('log'); ap.add_argument('poses')
ap.add_argument('--sub', type=int, default=10); ap.add_argument('--skip', type=int, default=50)
ap.add_argument('--dist', type=float, default=20.0); ap.add_argument('--thresh', type=float, default=0.4)
ap.add_argument('--name', default='')
a = ap.parse_args()

xyz = np.loadtxt(a.poses)[:, 1:4]
det = {}
times = []
nkf = None
rl = re.compile(r'\[Loop Detection\] triggle loop: (\d+)--(\d+), score:([-0-9.eE]+)')
rt = re.compile(r'\[Time\] descriptor extraction: ([0-9.eE+-]+)ms, query: ([0-9.eE+-]+)ms, update map:([0-9.eE+-]+)ms')
rk = re.compile(r'Total key frame number:(\d+)')
for line in open(a.log, errors='replace'):
    m = rl.search(line)
    if m:
        det[int(m.group(1))] = (int(m.group(2)), float(m.group(3)))
    m = rt.search(line)
    if m:
        times.append([float(x) for x in m.groups()])
    m = rk.search(line)
    if m:
        nkf = int(m.group(1))
if nkf is None:
    nkf = len(times)
    print('[eval] WARNING: no "Total key frame number" line (node did not finish?)')
kf_scan = np.array([min(a.sub * (k + 1), len(xyz) - 1) for k in range(nkf)])
P = xyz[kf_scan]
gt = np.zeros(nkf, bool)
for k in range(nkf):
    j = k - a.skip - 1
    if j >= 0:
        gt[k] = (np.linalg.norm(P[:j + 1] - P[k], axis=1) < a.dist).any()
queries = [k for k in range(nkf) if k > a.skip]
npos = int(gt.sum())
scores, correct = [], []
for k in queries:
    if k in det:
        c, s = det[k]
        scores.append(s); correct.append(np.linalg.norm(P[c] - P[k]) < a.dist)
scores = np.array(scores); correct = np.array(correct, bool)
order = np.argsort(-scores)
tp = np.cumsum(correct[order]); fp = np.cumsum(~correct[order])
prec = tp / np.maximum(tp + fp, 1); rec = tp / max(npos, 1)
f1 = np.where(prec + rec > 0, 2 * prec * rec / np.maximum(prec + rec, 1e-12), 0)
if not len(f1):
    prec = rec = f1 = np.zeros(1); order = np.zeros(1, int); scores = np.zeros(1)
i = int(np.argmax(f1))
r100 = rec[prec == 1.0].max() if (prec == 1.0).any() else 0.0
sel = scores > a.thresh
TP = int((correct & sel).sum()); FP = int((~correct & sel).sum())
T = np.array(times) if times else np.zeros((1, 3))
tag = 'seq %s: ' % a.name if a.name else ''
print('[eval] %skeyframes %d, queried %d, GT loop queries %d (dist < %.0f m, gap > %d keyframes), detections %d'
      % (tag, nkf, len(queries), npos, a.dist, a.skip, len(scores)))
print('[eval] %sF1max %.3f (P %.3f R %.3f at score > %.3f), recall@100%%P %.3f' %
      (tag, f1[i], prec[i], rec[i], scores[order][i] if len(scores) else 0, r100))
print('[eval] %sat default icp_threshold %.2f: TP %d FP %d -> precision %.3f recall %.3f' %
      (tag, a.thresh, TP, FP, TP / max(TP + FP, 1), TP / max(npos, 1)))
print('[eval] %stime per keyframe (ms, mean/median): descriptor %.1f/%.1f, query %.1f/%.1f, update %.2f/%.2f, total %.1f'
      % (tag, T[:, 0].mean(), np.median(T[:, 0]), T[:, 1].mean(), np.median(T[:, 1]), T[:, 2].mean(),
         np.median(T[:, 2]), T.sum(1).mean()))
# PR curve points (every ~5%% recall) for the log
pts = []
for r in np.arange(0.05, 1.0001, 0.05):
    idx = np.where(rec >= r - 1e-9)[0]
    if len(idx):
        pts.append('R%.2f:P%.3f' % (r, prec[idx[0]]))
print('[eval] %sPR curve: %s' % (tag, ' '.join(pts)))
with open(a.log + '.pr.csv', 'w') as f:
    f.write('score,precision,recall\n')
    for s, p, r in zip(scores[order], prec, rec):
        f.write('%.4f,%.4f,%.4f\n' % (s, p, r))
ok = nkf > a.skip and npos > 0 and f1[i] > 0.5
print('[eval] %s%s' % (tag, 'OK' if ok else 'BAD'))
sys.exit(0 if ok else 1)
