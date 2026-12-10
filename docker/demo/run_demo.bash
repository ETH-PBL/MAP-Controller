#!/bin/bash
# Headless MAP vs Pure Pursuit benchmark in the bundled F1TENTH simulator.
# Env: MAP_NAME (f), SCALES ("0.6 0.8 1.0 1.2"), CONTROLLERS ("MAP PP"), LAPS (3), TIMEOUT (s, 150)
MAP_NAME=${MAP_NAME:-f}
SCALES=${SCALES:-"0.6 0.8 1.0 1.2"}
CONTROLLERS=${CONTROLLERS:-"MAP PP"}
LAPS=${LAPS:-3}
TIMEOUT=${TIMEOUT:-150}
PORT=${ROS_MASTER_PORT:-11572}
OUTDIR=${OUTDIR:-/tmp/map_demo}
mkdir -p "$OUTDIR"
echo "[demo] map=$MAP_NAME scales=($SCALES) controllers=($CONTROLLERS) laps=$LAPS master port=$PORT"
for s in $SCALES; do
  for c in $CONTROLLERS; do
    f="$OUTDIR/${c}_${s}.json"; rm -f "$f"
    echo "[demo] ---- $c  scale=$s ----"
    timeout $((TIMEOUT + 60)) roslaunch -p "$PORT" map_demo demo.launch controller:=$c map_name:=$MAP_NAME \
        scale:=$s laps:=$LAPS timeout:=$TIMEOUT result_file:=$f 2>&1 \
      | grep --line-buffered -E '^\[eval\]|^Lap [0-9]|\[scaler\]|ERROR|Traceback|Error' 
    sleep 2
  done
done
python3 - "$OUTDIR" "$SCALES" "$CONTROLLERS" "$LAPS" <<'PY'
import json, os, sys
d, scales, ctrls, laps = sys.argv[1], sys.argv[2].split(), sys.argv[3].split(), int(sys.argv[4])
print('\n[demo] Summary (means over completed laps; lateral error = distance to waypoint polyline)')
print('%-6s %-5s %-9s %5s %10s %9s %9s %9s' % ('scale', 'ctrl', 'status', 'laps', 'lap[s]', 'rms[m]', 'mean[m]', 'max[m]'))
ok = True; n_ok = 0; res = {}
for s in scales:
    for c in ctrls:
        f = os.path.join(d, '%s_%s.json' % (c, s))
        if not os.path.exists(f):
            print('%-6s %-5s %-9s' % (s, c, 'no-result')); ok = False; continue
        r = json.load(open(f)); res[(s, c)] = r
        if r['laps']:
            print('%-6s %-5s %-9s %5d %10.3f %9.3f %9.3f %9.3f' % (s, c, r['status'], len(r['laps']), r['lap_time'], r['rms'], r['mean'], r['max']))
        else:
            print('%-6s %-5s %-9s %5d' % (s, c, r['status'], 0))
        if r['status'] == 'ok': n_ok += 1
for s in scales:
    a, b = res.get((s, 'MAP')), res.get((s, 'PP'))
    if a and b and a.get('laps') and b.get('laps') and a['status'] == b['status'] == 'ok':
        print('[demo] scale %s: MAP vs PP mean lateral error %.3f vs %.3f m (%+.1f%%), lap time %.3f vs %.3f s'
              % (s, a['mean'], b['mean'], 100 * (a['mean'] / b['mean'] - 1), a['lap_time'], b['lap_time']))
# PASS = the pipeline works: every controller completes the requested laps at the lowest scale
low = scales[0]
passed = all(res.get((low, c), {}).get('status') == 'ok' for c in ctrls)
print('[demo] RESULT: %s (%d/%d runs completed %d laps)' % ('PASS' if passed else 'FAIL', n_ok, len(scales) * len(ctrls), laps))
PY
