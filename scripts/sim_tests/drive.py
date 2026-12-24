"""teleop a sim robot through the dashboard with ground-truth feedback.
python3 drive.py ROBOT fwd|back AXIS CMP VALUE      e.g. fwd x >= 0.36   (drive until gt[axis] CMP value)
python3 drive.py ROBOT turn YAW_DEG                  rotate in place to yaw (deg)"""
import json, math, sys, time, urllib.request
B = 'http://localhost:8080'


def post(path, d):
    r = urllib.request.Request(B + path, json.dumps(d).encode(), {'Content-Type': 'application/json'})
    return json.load(urllib.request.urlopen(r, timeout=5))


def gt(rid):
    d = json.load(urllib.request.urlopen(B + '/api/state', timeout=5))
    return next(r['gt'] for r in d['robots'] if r['id'] == rid)


rid, mode = sys.argv[1], sys.argv[2]
t0 = time.time()
try:
    if mode in ('fwd', 'back'):
        ax, cmp, val = 'xy'.index(sys.argv[3]), sys.argv[4], float(sys.argv[5])
        v = 0.08 if mode == 'fwd' else -0.08
        while time.time() - t0 < 20:
            p = gt(rid)
            if (p[ax] >= val) if cmp == '>=' else (p[ax] <= val):
                break
            post('/api/teleop', {'robot': rid, 'linear': v, 'angular': 0.0})
            time.sleep(0.1)
    else:
        target = math.radians(float(sys.argv[3]))
        while time.time() - t0 < 20:
            p = gt(rid)
            e = math.atan2(math.sin(target - p[2]), math.cos(target - p[2]))
            if abs(e) < 0.04:
                break
            post('/api/teleop', {'robot': rid, 'linear': 0.0, 'angular': max(-0.8, min(0.8, 2.0 * e)) if abs(e) > 0.2 else 0.3 * (1 if e > 0 else -1)})
            time.sleep(0.1)
finally:
    post('/api/teleop', {'robot': rid, 'linear': 0.0, 'angular': 0.0})
time.sleep(0.5)
print(rid, mode, [round(v, 3) for v in gt(rid)], f'{time.time() - t0:.1f}s')
