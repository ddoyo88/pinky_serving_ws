"""all staggered pairs: first robot -> table A, 10 s later the other robot -> table B (6 x 6 x 2 orders).
python3 matrix.py [first_robot ...]   results appended to matrix.jsonl (skips pairs already there)."""
import json, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, 'matrix.jsonl')
T = ['T1', 'T2', 'T3', 'T4', 'T5', 'T6']
firsts = sys.argv[1:] or ['serving1', 'serving2']
done = set()
if os.path.exists(OUT):
    for line in open(OUT):
        d = json.loads(line)
        done.add((d['first'], d['a'], d['b']))


def sh(cmd, timeout):
    try:
        return subprocess.run(cmd, shell=True, capture_output=True, text=True, timeout=timeout, cwd=HERE).stdout
    except subprocess.TimeoutExpired as e:
        return (e.stdout or b'').decode() if isinstance(e.stdout, bytes) else (e.stdout or '') + '\nTIMEOUT'


for first in firsts:
    second = 'serving2' if first == 'serving1' else 'serving1'
    for a in T:
        for b in T:
            if (first, a, b) in done:
                continue
            t0 = time.time()
            out = sh(f'python3 scen.py pair {first} {a} {second} {b} 10', 900)
            line = next((l for l in out.splitlines() if ' pair ' in l), '')
            ok = line.split('{')[1].count("'idle'") == 2 if '{' in line else False
            stops = [l.split(':', 3)[-1].strip() for l in out.splitlines() if 'at_table' in l and '<-' not in l]
            rec = {'first': first, 'a': a, 'b': b, 'ok': ok, 's': round(time.time() - t0), 'stops': stops,
                   'result': line[-200:], 'tail': '' if ok else out[-1500:]}
            with open(OUT, 'a') as f:
                f.write(json.dumps(rec, ensure_ascii=False) + '\n')
            print(time.strftime('%X'), first, a, b, 'OK' if ok else 'FAIL', rec['s'], stops, flush=True)
            if not ok:                      # start clean for the next pair
                sh('bash restart.sh', 300)
