"""print the last trip of each robot's serve_tour log with times"""
import json, re, sys, time, urllib.request
n = int(sys.argv[1]) if len(sys.argv) > 1 else 1
for r in ('serving1', 'serving2'):
    L = json.load(urllib.request.urlopen(f'http://localhost:8080/api/proc/log?robot={r}&item=serve_tour'))['lines']
    ks = [i for i, l in enumerate(L) if '[to_table]' in l]
    k = ks[-n] if len(ks) >= n else 0
    print('=====', r)
    last = ''
    for l in L[k:]:
        m = re.search(r'\[(\d{10}\.\d+)\]', l)
        if m:
            last = time.strftime('%X', time.localtime(float(m.group(1)))); continue
        print(f'{last:>9}  {l.strip()[:130]}')
