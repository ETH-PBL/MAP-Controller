#!/usr/bin/env python3
"""Record lap times and lateral tracking error (perpendicular distance to the waypoint polyline).

A lap starts/ends when the nearest-waypoint index wraps around (passes waypoint 0), like the
upstream time_error_tracker. The out-lap before the first crossing is ignored. The run is marked
'offtrack' if the lateral error exceeds the track half-width (max(d_left, d_right)) of the nearest
waypoint, and 'stalled' if no progress is made for 5 s. Writes a JSON result and shuts down.
"""
import json
import time
import numpy as np
import rospy
from geometry_msgs.msg import PoseStamped
from f110_msgs.msg import WpntArray

rospy.init_node('lap_evaluator')
N_LAPS = int(rospy.get_param('~laps', 3))
TIMEOUT = float(rospy.get_param('~timeout', 120))
OUT = rospy.get_param('~result_file', '/tmp/result.json')
LABEL = rospy.get_param('~label', '')

wp = None
bounds = None
pose = None

def wp_cb(m):
    global wp, bounds
    wp = np.array([[w.x_m, w.y_m] for w in m.wpnts])
    bounds = np.array([max(w.d_left, w.d_right) for w in m.wpnts])

def pose_cb(m):
    global pose
    pose = (m.pose.position.x, m.pose.position.y, time.time())

rospy.Subscriber('/global_waypoints', WpntArray, wp_cb)
rospy.Subscriber('/car_state/pose', PoseStamped, pose_cb)

def lateral(p, wp):
    d = np.linalg.norm(wp - p, axis=1)
    i = int(np.argmin(d))
    n = len(wp)
    best = d[i]
    for j in (i - 1, i):  # segments (j, j+1) adjacent to nearest point
        a, b = wp[j % n], wp[(j + 1) % n]
        ab = b - a
        L2 = ab.dot(ab)
        if L2 < 1e-12:
            continue
        t = np.clip((p - a).dot(ab) / L2, 0, 1)
        best = min(best, np.linalg.norm(p - (a + t * ab)))
    return i, best

laps, errs = [], []
status = 'timeout'
t0 = time.time()
lap_start = None
prev_i = None
last_progress = time.time()
rate = rospy.Rate(100)
while not rospy.is_shutdown():
    if time.time() - t0 > TIMEOUT:
        break
    if wp is None or pose is None or len(wp) < 3:
        t0 = time.time() if wp is None else t0
        rate.sleep()
        continue
    p = np.array(pose[:2])
    i, e = lateral(p, wp)
    n = len(wp)
    if prev_i is not None and i != prev_i:
        last_progress = time.time()
    if prev_i is not None and prev_i > 0.8 * n and i < 0.2 * n:  # crossed waypoint 0
        now = time.time()
        if lap_start is not None and errs:
            a = np.array(errs)
            laps.append(dict(lap=len(laps) + 1, time=now - lap_start,
                             rms=float(np.sqrt(np.mean(a ** 2))), mean=float(np.mean(a)),
                             max=float(np.max(a))))
            print('[eval] %s lap %d: t=%.3f s  rms=%.3f  mean=%.3f  max=%.3f m'
                  % (LABEL, len(laps), now - lap_start, laps[-1]['rms'], laps[-1]['mean'],
                     laps[-1]['max']), flush=True)
            if len(laps) >= N_LAPS:
                status = 'ok'
                break
        lap_start = now
        errs = []
    prev_i = i
    if lap_start is not None:
        errs.append(e)
    if e > bounds[i] + 0.05:
        status = 'offtrack'
        print('[eval] %s OFF TRACK: lateral error %.2f m > half-width %.2f m at waypoint %d'
              % (LABEL, e, bounds[i], i), flush=True)
        break
    if time.time() - last_progress > 5.0:
        status = 'stalled'
        print('[eval] %s STALLED at waypoint %d' % (LABEL, i), flush=True)
        break
    rate.sleep()

res = dict(label=LABEL, status=status, laps=laps)
if laps:
    res.update(lap_time=float(np.mean([l['time'] for l in laps])),
               rms=float(np.mean([l['rms'] for l in laps])),
               mean=float(np.mean([l['mean'] for l in laps])),
               max=float(np.max([l['max'] for l in laps])))
with open(OUT, 'w') as f:
    json.dump(res, f)
print('[eval] %s status=%s laps=%d' % (LABEL, status, len(laps)), flush=True)
rospy.signal_shutdown('done')
