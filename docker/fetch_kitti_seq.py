#!/usr/bin/env python3
"""(From the SD-SGM / SSC replications; also extracts calib.txt.) Fetch one KITTI odometry sequence (velodyne scans, times.txt, GT poses) without
downloading the 80 GB data_odometry_velodyne.zip: the zips are stored uncompressed,
so individual members are read with HTTP range requests (pip install remotezip).

  python3 fetch_kitti_seq.py 07 /path/to/kitti      ->  /path/to/kitti/dataset/sequences/07/...
Seq 07: 1101 scans, 2.1 GB (loop closure at scans ~1045-1100 back to scans 0-28).
Use --max N to fetch only the first N scans.
"""
import argparse
import time
import os
from concurrent.futures import ThreadPoolExecutor
from remotezip import RemoteZip

BASE = 'https://s3.eu-central-1.amazonaws.com/avg-kitti/'
ap = argparse.ArgumentParser()
ap.add_argument('seq'); ap.add_argument('out')
ap.add_argument('--max', type=int, default=0); ap.add_argument('--threads', type=int, default=8)
a = ap.parse_args()

with RemoteZip(BASE + 'data_odometry_calib.zip') as cz:
    for f in ('times.txt', 'calib.txt'):
        cz.extract('dataset/sequences/%s/%s' % (a.seq, f), a.out)
try:
    RemoteZip(BASE + 'data_odometry_poses.zip').extract('dataset/poses/%s.txt' % a.seq, a.out)
except KeyError:
    pass  # sequences 11-21 have no public ground truth

url = BASE + 'data_odometry_velodyne.zip'
sizes = {i.filename: i.file_size for i in RemoteZip(url).infolist()
         if i.filename.startswith('dataset/sequences/%s/velodyne/' % a.seq) and i.filename.endswith('.bin')}
names = sorted(sizes)
if a.max:
    names = names[:a.max]
names = [n for n in names if not (os.path.isfile(os.path.join(a.out, n))  # resume: skip complete files
                                  and os.path.getsize(os.path.join(a.out, n)) == sizes[n])]
print('fetching %d scans' % len(names), flush=True)

def get(chunk):
    done = 0
    for attempt in range(10):  # S3 occasionally resets connections: reopen and continue
        try:
            with RemoteZip(url) as z:
                for n in chunk[done:]:
                    z.extract(n, a.out)
                    done += 1
            return done
        except Exception as e:
            print('retry after error: %s' % e, flush=True)
            time.sleep(5)
    raise RuntimeError('too many errors')

with ThreadPoolExecutor(a.threads) as ex:
    print('done:', sum(ex.map(get, [names[i::a.threads] for i in range(a.threads)])), 'scans', flush=True)
