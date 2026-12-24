"""serving scenarios against the dashboard (localhost:8080).
python3 scen.py ready                      wait until both serve_tour are idle at their pickup
python3 scen.py single ROBOT T1 T2 ...     one robot, trips in order (stops at the first that does not come home)
python3 scen.py pair R1 TA R2 TB [gap]     R1 leaves for TA, gap s later R2 for TB; both served, both home
python3 scen.py log ROBOT [item]           serve_tour log (no navigator lines)
"""
import json, sys, time, urllib.request
B = 'http://localhost:8080'


def post(path, d):
    r = urllib.request.Request(B + path, json.dumps(d).encode(), {'Content-Type': 'application/json'})
    try:
        return json.load(urllib.request.urlopen(r, timeout=10))
    except Exception as e:
        return {'error': str(e)}


def proc(rid, item='serve_tour'):
    return json.load(urllib.request.urlopen(f'{B}/api/proc/log?robot={rid}&item={item}', timeout=10))


def svc(rid):
    d = json.load(urllib.request.urlopen(B + '/api/state', timeout=10))
    return d['fleet']['service']['robots'].get(rid) or {}


def gt():
    d = json.load(urllib.request.urlopen(B + '/api/state', timeout=10))
    return {r['id']: [round(v, 3) for v in (r.get('gt') or [])] for r in d['robots']}


def T():
    return time.strftime('%X')


def wait(rid, want, tmax=300, after=0):
    t0 = time.time()
    while time.time() - t0 < tmax:
        s = svc(rid)
        if s.get('state') in want and (s.get('t') or 0) > after:
            print(f'{T()} {rid}: {s["state"]} {s.get("stop", "")} ({time.time() - t0:.0f}s)', flush=True)
            return s['state']
        time.sleep(1)
    print(f'{T()} {rid}: TIMEOUT in {svc(rid).get("state")}', flush=True)
    return 'timeout'


def go(rid, t):
    t0 = time.time()
    print(T(), rid, '<-', t, post('/api/service', {'action': 'loaded', 'robot': rid, 'table': t}), flush=True)
    return t0


def finish(rid, t0):
    r = wait(rid, ('at_table', 'failed'), after=t0)
    if r == 'at_table':
        print(T(), rid, 'taken', post('/api/service', {'action': 'taken', 'robot': rid}), flush=True)
        t1 = time.time()
        return wait(rid, ('idle', 'failed'), after=t1)
    return r


def notes(rid, n=80):
    for l in proc(rid)['lines'][-n:]:
        if any(k in l for k in ('failed', 'align', 'done at')):
            print('   ', l.strip(), flush=True)


n = sys.argv[1]
if n == 'ready':
    for _ in range(200):
        ok = 0
        for r in ('serving1', 'serving2'):
            try:
                st = proc(r)['status']
                ok += st.get('state') == 'running' and 'idle' in (st.get('last') or '')
            except Exception:
                pass
        if ok == 2:
            print('ready', gt()); break
        time.sleep(3)
    else:
        print('not ready')
elif n == 'single':
    rid = sys.argv[2]
    for t in sys.argv[3:]:
        r = finish(rid, go(rid, t))
        print(T(), rid, t, '->', r, gt(), flush=True)
        if r != 'idle':
            notes(rid); print('STOP: robot not home', flush=True); break
elif n == 'pair':
    r1, ta, r2, tb = sys.argv[2:6]
    gap = float(sys.argv[6]) if len(sys.argv) > 6 else 10
    t1 = go(r1, ta)
    time.sleep(gap)
    t2 = go(r2, tb)
    import threading
    res = {}
    th = [threading.Thread(target=lambda r=r, t=t: res.__setitem__(r, finish(r, t))) for r, t in ((r1, t1), (r2, t2))]
    [x.start() for x in th]; [x.join() for x in th]
    print(T(), 'pair', ta, tb, '->', res, gt(), flush=True)
    for r in (r1, r2):
        if res[r] != 'idle':
            notes(r)
elif n == 'log':
    for l in proc(sys.argv[2], sys.argv[3] if len(sys.argv) > 3 else 'serve_tour')['lines']:
        if 'basic_navigator' not in l:
            print(l)
