#!/usr/bin/env python3
"""카페 배치 실측용 도면 (자유 주행 레이아웃): config/cafe_layout.yaml + config/poses.yaml (generate 결과)에서

  1쪽  치수 도면 — 벽 · 테이블 · 의자 · 픽업존 사이 거리 전부 (mm), 트레이 자리(분홍)
  2쪽  좌표 표 — 테이블 · 의자 · 픽업존 테이프 · 트레이 자리(서빙 12곳 + 픽업 2곳)의 x · y 범위

    ros2 run pinky_serving_sim build_plan        # -> docs/cafe_build_plan.pdf (2쪽) + docs/assets/cafe_build_plan.png (1쪽)

원점 = 바닥 안쪽 왼쪽 아래 모서리, x 오른쪽 · y 위쪽 (= 맵 좌표 × 1000). 줄자로 모서리 좌표만 찍으면 나머지가 맞음.
"""
import argparse
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

from .cut_templates import FONT  # noqa: E402  (registers the Hangul font)
from .layout import LAYOUT, PKG_DIR  # noqa: E402

C_TABLE, C_CHAIR, C_STOP = '#c48a55', '#e6b980', 'deeppink'
FACING = {0: '동', 90: '북', 180: '서', -90: '남', -180: '서'}


def load(cfg):
    L = yaml.safe_load(Path(cfg).read_text())
    pf = Path(cfg).with_name('poses.yaml')
    P = (yaml.safe_load(pf.read_text()) or {}).get('poses', {}) if pf.exists() else {}
    W, H = L['field']['size']
    tw, th = L['furniture']['table']['size'][:2]
    cw, cd = L['furniture']['chair']['size'][:2]
    tables, chairs = {}, []
    for n, t in L['tables'].items():
        cx, cy = t['center']
        tables[n] = (cx - tw / 2, cy - th / 2, cx + tw / 2, cy + th / 2)
        for k, d in enumerate((-1, 1)):
            if t.get('chairs') == 'x':
                px, py = cx + d * (tw / 2 + cw / 2), cy
            elif t.get('chairs') == 'y':
                px, py = cx, cy + d * (th / 2 + cd / 2)
            else:
                continue
            chairs.append((f'{n} 의자{k + 1}', (px - cw / 2, py - cd / 2, px + cw / 2, py + cd / 2)))
    rb, tr = L['robot']['body'], L['robot']['tray']
    off = rb['rear'] - tr['gap'] - tr['length'] / 2       # base -> tray centre, along the heading
    trays = {}
    for n, p in sorted(P.items()):
        if not n.startswith(('serve_', 'pickup_')):
            continue
        yw = p['yaw']
        x, y = p['x'] * 1000, p['y'] * 1000
        cx, cy = x + math.cos(yw) * off, y + math.sin(yw) * off
        hx, hy = (tr['length'] / 2, tr['width'] / 2) if abs(math.cos(yw)) > .7 else (tr['width'] / 2, tr['length'] / 2)
        trays[n] = {'robot': (x, y), 'face': FACING[round(math.degrees(yw) / 90) * 90], 'c': (cx, cy),
                    'r': (cx - hx, cy - hy, cx + hx, cy + hy)}
    return L, (W, H), (tw, th), (cw, cd), tables, chairs, trays


def page_dims(pdf, c, png):
    L, (W, H), (tw, th), (cw, cd), T, chairs, trays = c
    fig = plt.figure(figsize=(16.5, 11.7))                 # A3 landscape
    ax = fig.add_axes([0.04, 0.05, 0.92, 0.86])
    ax.add_patch(Rectangle((0, 0), W, H, fill=False, lw=2))
    for n, z in L['zones'].items():
        x0, y0, x1, y1 = z['rect']
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=z['color'], alpha=.5))
        ax.text((x0 + x1) / 2, y1 - 18, f'{n.replace("pickup_", "픽업 ")} 테이프 {x1 - x0}×{y1 - y0}',
                ha='center', va='center', fontsize=9, family=FONT)
    for n, (x0, y0, x1, y1) in T.items():
        ax.add_patch(Rectangle((x0, y0), tw, th, color=C_TABLE))
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, f'{n}\n({x0:.0f}, {y0:.0f})', ha='center', va='center',
                fontsize=9, weight='bold')
    for _, (x0, y0, x1, y1) in chairs:
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color=C_CHAIR))
    for n, t in trays.items():
        x0, y0, x1, y1 = t['r']
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ec=C_STOP, lw=1.2,
                               ls='--' if n.endswith('_v') else '-'))
        ax.plot(*t['c'], '+', color=C_STOP, ms=5)
    arm = L.get('doosan_arm')
    if arm:
        ax.add_patch(Circle(arm['base'], arm['radius'], color='#9aa5b1'))
        ax.text(arm['base'][0], arm['base'][1] + arm['radius'] + 15, '두산 팔', ha='center', fontsize=8, family=FONT)

    def dim(a, b, at, horiz, col='crimson', off=0):
        if abs(b - a) < 1:
            return
        if horiz:
            ax.annotate('', (a, at), (b, at), arrowprops=dict(arrowstyle='<->', color=col, lw=1))
            ax.text((a + b) / 2, at + 8 + off, f'{abs(b - a):.0f}', color=col, ha='center', fontsize=9, weight='bold')
        else:
            ax.annotate('', (at, a), (at, b), arrowprops=dict(arrowstyle='<->', color=col, lw=1))
            ax.text(at + 6, (a + b) / 2 + off, f'{abs(b - a):.0f}', color=col, va='center', fontsize=9, weight='bold')

    def row_x(names):                                    # tables in a row along x, with their x chairs
        xs = [0]
        for n in sorted(names, key=lambda n: T[n][0]):
            xs += [T[n][0] - cw, T[n][0], T[n][2], T[n][2] + cw]
        return xs + [W]

    def row_y(names):
        ys = [0]
        for n in sorted(names, key=lambda n: T[n][1]):
            ys += [T[n][1] - cd, T[n][1], T[n][3], T[n][3] + cd]
        return ys + [H]

    rows = {}
    for n, t in L['tables'].items():
        rows.setdefault((t.get('chairs'), t['center'][1] if t.get('chairs') == 'x' else t['center'][0]), []).append(n)
    for (kind, at), names in rows.items():
        if kind == 'x':
            xs = row_x(names)
            y = at + (45 if at > H / 2 else -45)
            for i in range(len(xs) - 1):
                dim(xs[i], xs[i + 1], y, True, off=(0 if i % 2 else -24))
        elif kind == 'y':
            ys = row_y(names)
            x = min(T[n][0] for n in names) - 30
            for i in range(len(ys) - 1):
                dim(ys[i], ys[i + 1], x, False)
    zs = sorted(L['zones'].values(), key=lambda z: z['rect'][1])
    zx = max(z['rect'][2] for z in zs) + 25
    ys = [0] + [v for z in zs for v in (z['rect'][1], z['rect'][3])] + [H]
    for i in range(len(ys) - 1):
        dim(ys[i], ys[i + 1], zx, False, col='teal')
    mid_y = (zs[0]['rect'][3] + zs[-1]['rect'][1]) / 2
    left = [r for n, r in chairs] + list(T.values())
    dim(0, zs[0]['rect'][0], mid_y, True, col='teal', off=-22)
    first = min(r[0] for r in left)
    dim(zs[0]['rect'][2], first, mid_y, True, col='teal')
    top = [r for r in T.values() if r[3] >= H - 1]
    bot = [r for r in T.values() if r[1] <= 1]
    if top and bot:
        x = (min(r[0] for r in top) + max(r[2] for r in top)) / 2 + 100
        dim(max(r[3] for r in bot), min(r[1] for r in top), x, False, col='navy')
    east = [r for r in T.values() if r[2] >= W - 1]
    if east:
        dim(zs[0]['rect'][2], min(r[0] for r in east), mid_y + 80, True, col='navy')
    # corner gaps: each top/bottom row's east chair to the nearest east-wall chair
    for row in (top, bot):
        if not row or not east:
            continue
        a = max(row, key=lambda r: r[2])
        ac = [r for _, r in chairs if r[0] >= a[2] - 1 and r[1] >= a[1] - 1 and r[3] <= a[3] + 1]
        up = a[1] > H / 2
        for b in east:
            bc = [r for _, r in chairs if r[0] >= b[0] - 1 and r[2] <= b[2] + 1]
            if not ac or not bc:
                continue
            ca = ac[0]
            cb = max(bc, key=lambda r: r[3]) if up else min(bc, key=lambda r: r[1])
            if (cb[3] < ca[1]) if up else (cb[1] > ca[3]):
                yb = cb[3] if up else cb[1]
                dim(ca[2], cb[0], yb, True, col='purple', off=(-24 if up else 4))
                dim(yb, ca[1] if up else ca[3], ca[2] + 5, False, col='purple')
                break
    ax.set_xlim(-200, W + 60)
    ax.set_ylim(-60, H + 60)
    ax.set_aspect('equal')
    ax.set_xticks(range(0, W + 1, 100))
    ax.set_yticks(range(0, H + 1, 100))
    ax.grid(alpha=.2)
    fig.suptitle(f'핑키 서빙 카페 배치 치수 (mm) — 바닥 안쪽 {W}×{H}, 원점 = 안쪽 왼쪽 아래 모서리, '
                 f'테이블 글자 = 왼쪽 아래 모서리 좌표', fontsize=14, family=FONT, y=0.97)
    fig.text(0.5, 0.925, f'테이블 {tw}×{th} · 의자 {cw}×{cd} (테이블에 붙임) · 빨강/청록 = 줄 따라 거리 · 남색 = 가운데 빈 곳 · '
             f'보라 = 모서리 틈 · 분홍 = 트레이 자리 (실선 가로 · 점선 세로, + = 가운데)', ha='center', fontsize=10,
             family=FONT)
    if png:
        fig.savefig(png, dpi=110)
    pdf.savefig(fig)
    plt.close(fig)


def page_table(pdf, c):
    L, (W, H), _, _, T, chairs, trays = c
    fig = plt.figure(figsize=(11.7, 16.5))                 # A3 portrait
    fig.text(0.5, 0.975, '좌표 표 (mm, 원점 = 바닥 안쪽 왼쪽 아래 모서리)', ha='center', fontsize=15, family=FONT, weight='bold')
    sections = [
        ('테이블', ['이름', 'x 범위', 'y 범위', '가운데'],
         [[n, f'{r[0]:.0f} ~ {r[2]:.0f}', f'{r[1]:.0f} ~ {r[3]:.0f}', f'({(r[0] + r[2]) / 2:.0f}, {(r[1] + r[3]) / 2:.0f})']
          for n, r in T.items()]),
        ('의자', ['이름', 'x 범위', 'y 범위', ''],
         [[n, f'{r[0]:.0f} ~ {r[2]:.0f}', f'{r[1]:.0f} ~ {r[3]:.0f}', ''] for n, r in chairs]),
        ('픽업존 바닥 테이프', ['이름', 'x 범위', 'y 범위', '크기'],
         [[n, f'{z["rect"][0]} ~ {z["rect"][2]}', f'{z["rect"][1]} ~ {z["rect"][3]}',
           f'{z["rect"][2] - z["rect"][0]}×{z["rect"][3] - z["rect"][1]}'] for n, z in L['zones'].items()]),
        ('트레이 자리 (분홍 표시, 컵 홀더 77×96) — serve_T = 가로, serve_T_v = 세로', ['자리', '트레이 x 범위', '트레이 y 범위',
                                                                         '트레이 가운데 · 로봇 중심 · 바라보는 쪽'],
         [[n, f'{t["r"][0]:.0f} ~ {t["r"][2]:.0f}', f'{t["r"][1]:.0f} ~ {t["r"][3]:.0f}',
           f'({t["c"][0]:.0f}, {t["c"][1]:.0f}) · ({t["robot"][0]:.0f}, {t["robot"][1]:.0f}) · {t["face"]}']
          for n, t in trays.items()]),
    ]
    y = 0.94
    cols = [0.06, 0.24, 0.42, 0.60]
    for title, head, rows in sections:
        fig.text(0.05, y, title, fontsize=12, family=FONT, weight='bold')
        y -= 0.022
        for k, h in enumerate(head):
            fig.text(cols[k], y, h, fontsize=9.5, family=FONT, color='#555')
        y -= 0.018
        for i, row in enumerate(rows):
            if i % 2 == 0:
                fig.patches.append(Rectangle((0.05, y - 0.005), 0.9, 0.017, transform=fig.transFigure, fc='#f3f3f3',
                                             ec='none', zorder=0))
            for k, cell in enumerate(row):
                fig.text(cols[k], y, cell, fontsize=9.5, family=FONT, weight='bold' if k == 0 else 'normal')
            y -= 0.017
        y -= 0.02
    pdf.savefig(fig)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-c', '--config', default=None, help='cafe_layout.yaml (default: the package one)')
    ap.add_argument('-o', '--output', default=None, help='PDF path (default: docs/cafe_build_plan.pdf)')
    a = ap.parse_args()
    cfg = Path(a.config) if a.config else Path(LAYOUT)
    c = load(cfg)
    docs = PKG_DIR.parents[1] / 'docs'
    out = Path(a.output) if a.output else docs / 'cafe_build_plan.pdf'
    png = (docs / 'assets' / 'cafe_build_plan.png') if not a.output else out.with_suffix('.png')
    out.parent.mkdir(parents=True, exist_ok=True)
    png.parent.mkdir(parents=True, exist_ok=True)
    with PdfPages(out) as pdf:
        page_dims(pdf, c, png)
        page_table(pdf, c)
    print(f'카페 배치: {out} · 그림: {png}')


if __name__ == '__main__':
    main()
