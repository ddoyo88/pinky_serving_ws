"""실제 배치용 치수 도면: cafe_layout.yaml(mm) → docs/assets/layout_dims.png (가구 · 픽업존 사이 거리 전부)"""
import yaml, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

L = yaml.safe_load(open('src/pinky_serving_sim/config/cafe_layout.yaml'))
W, H = L['field']['size']; tw, th = L['furniture']['table']['size'][:2]; cw, cd = L['furniture']['chair']['size'][:2]
T = {n: (t['center'][0] - tw / 2, t['center'][1] - th / 2, t['center'][0] + tw / 2, t['center'][1] + th / 2, t.get('chairs'))
     for n, t in L['tables'].items()}
fig, ax = plt.subplots(figsize=(15, 11))
ax.add_patch(Rectangle((0, 0), W, H, fill=False, lw=2))
for n, r in L['zones'].items():
    x0, y0, x1, y1 = r['rect']; ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=r['color'], alpha=.5))
    ax.text((x0 + x1) / 2, (y0 + y1) / 2, f'{n}\n{x1-x0}×{y1-y0}', ha='center', va='center', fontsize=9)
for n, (x0, y0, x1, y1, ch) in T.items():
    ax.add_patch(Rectangle((x0, y0), tw, th, color='#c48a55'))
    ax.text((x0 + x1) / 2, (y0 + y1) / 2, f'{n}\n({x0:.0f},{y0:.0f})', ha='center', va='center', fontsize=9, weight='bold')
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    for d in (-1, 1):
        if ch == 'x': ax.add_patch(Rectangle((cx + d * (tw / 2 + cw / 2) - cw / 2, cy - cd / 2), cw, cd, color='#e6b980'))
        else: ax.add_patch(Rectangle((cx - cw / 2, cy + d * (th / 2 + cd / 2) - cd / 2), cw, cd, color='#e6b980'))

def dim(a, b, at, horiz, c='crimson', off=0):
    if horiz: ax.annotate('', (a, at), (b, at), arrowprops=dict(arrowstyle='<->', color=c, lw=1)); ax.text((a + b) / 2, at + 8 + off, f'{abs(b-a):.0f}', color=c, ha='center', fontsize=9, weight='bold')
    else: ax.annotate('', (at, a), (at, b), arrowprops=dict(arrowstyle='<->', color=c, lw=1)); ax.text(at + 6, (a + b) / 2 + off, f'{abs(b-a):.0f}', color=c, va='center', fontsize=9, weight='bold')
# 가로 (위 줄 · 아래 줄): 왼벽 → 왼의자 → 테이블 → … → 오른벽
for y, (a, b) in ((930, ('T1', 'T2')), (30, ('T5', 'T6'))):
    A, B = T[a], T[b]
    xs = [0, A[0] - cw, A[0], A[2], A[2] + cw, B[0] - cw, B[0], B[2], B[2] + cw, W]
    for i in range(len(xs) - 1):
        if xs[i + 1] - xs[i] > 0: dim(xs[i], xs[i + 1], y + (25 if i % 2 else -25) * (1 if y > 500 else -1) * 0 + (0 if i % 2 else 0), True, off=(0 if i % 2 else -24))
# 세로 (오른쪽 벽 줄): 아래벽 → T4 의자 → T4 → 의자 → 틈 → T3 의자 → T3 → 의자 → 위벽
A, B = T['T4'], T['T3']
ys = [0, A[1] - cd, A[1], A[3], A[3] + cd, B[1] - cd, B[1], B[3], B[3] + cd, H]
for i in range(len(ys) - 1): dim(ys[i], ys[i + 1], 1190, False)
# 세로 (가운데): 아래 줄 테이블 위 → 위 줄 테이블 아래, 의자끼리
dim(T['T5'][3], T['T1'][1], 690 + 100, False, c='navy'); dim(T['T5'][3] - 40, T['T1'][1] + 40, 690 - 120, False, c='gray')
# 왼쪽 벽 줄: 아래벽 → pickup_1 → 사이 → pickup_2 → 위벽, 벽 → 픽업 오른끝, 픽업 → 왼 의자
p1, p2 = L['zones']['pickup_1']['rect'], L['zones']['pickup_2']['rect']
for a, b in ((0, p1[1]), (p1[1], p1[3]), (p1[3], p2[1]), (p2[1], p2[3]), (p2[3], H)): dim(a, b, 300, False, c='teal')
dim(0, p1[0], 480, True, c='teal', off=-20); dim(p1[2], T['T1'][0] - cw, 480, True, c='teal'); dim(p1[2], T['T3'][0], 560, True, c='navy')
# 대각선 틈: T2 오른 의자 ↔ T3 위 의자, T6 오른 의자 ↔ T4 아래 의자 (x 틈 · y 틈)
for a, b, s in (('T2', 'T3', 1), ('T6', 'T4', -1)):
    A, B = T[a], T[b]; cx_ = A[2] + cw; cy_ = (A[1] + A[3]) / 2 - s * cd / 2   # 의자 모서리
    by = B[3] + cd if s > 0 else B[1] - cd
    bx = (B[0] + B[2]) / 2 - cw / 2
    dim(cx_, bx, by, True, c='purple', off=(-24 if s > 0 else 4)); dim(by, cy_, cx_ + 5, False, c='purple')
    dim(A[2], B[0], (A[1] if s > 0 else A[3]) - s * 15, True, c='gray', off=-24 if s > 0 else 4)
# 트레이 자리 (분홍, 바닥 테이프): poses.yaml 서빙 자리 + 컵 홀더 오프셋 → 트레이 상자
import math
P = yaml.safe_load(open('src/pinky_serving_sim/config/poses.yaml'))['poses']
rb, tr = L['robot']['body'], L['robot']['tray']; off = rb['rear'] - tr['gap'] - tr['length'] / 2
for n, p in P.items():
    if not n.startswith(('serve_', 'pickup_')): continue
    yw = p['yaw']; cx, cy = p['x'] * 1000 + math.cos(yw) * off, p['y'] * 1000 + math.sin(yw) * off
    hx, hy = (tr['length'] / 2, tr['width'] / 2) if abs(math.cos(yw)) > .7 else (tr['width'] / 2, tr['length'] / 2)
    ax.add_patch(Rectangle((cx - hx, cy - hy), 2 * hx, 2 * hy, fill=False, ec='deeppink', lw=1.2, ls='--' if n.endswith('_v') else '-'))
    ax.plot(cx, cy, '+', color='deeppink', ms=5)
ax.set_xlim(-60, W + 60); ax.set_ylim(-60, H + 60); ax.set_aspect('equal')
ax.set_xticks(range(0, W + 1, 100)); ax.set_yticks(range(0, H + 1, 100)); ax.grid(alpha=.2)
ax.set_title(f'Cafe layout dimensions (mm) — floor {W}×{H}, origin = inner bottom-left corner; table label = its bottom-left corner\n'
             f'table {tw}×{th}, chair {cw}×{cd} (touching table); red/teal = gaps along a row, navy/gray = open middle, purple = diagonal corner gaps; pink = tray drop spots (solid = side-on, dashed = _v end-on, + = centre)')
fig.savefig('docs/assets/layout_dims.png', dpi=110, bbox_inches='tight'); print('ok')
