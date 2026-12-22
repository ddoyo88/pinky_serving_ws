#!/usr/bin/env python3
"""카페 배치 한눈에 보기: one page with the floor of config/cafe_layout.yaml and, for every table, its distance
from the four outer walls (inside faces), plus the same for the chairs, the pickup-zone tape and the arm.

    ros2 run pinky_serving_sim build_plan        # -> docs/cafe_build_plan.pdf (1쪽) + docs/assets/cafe_build_plan.png
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Circle, Rectangle  # noqa: E402

from .cut_templates import FONT  # noqa: E402  (registers the Hangul font)
from .layout import LAYOUT, PKG_DIR  # noqa: E402

A4L = (297.0, 210.0)       # mm, landscape
C_TABLE, C_SEAT, C_BACK = '#d9b48f', '#efdcc4', '#8a5a2b'
C_ZONE, C_ARM, C_STOP, C_DIM = '#2f8be6', '#7b61ff', '#ff4f9a', '#333333'


def load(cfg):
    c = yaml.safe_load(Path(cfg).read_text())
    poses_file = Path(cfg).with_name('poses.yaml')
    p = yaml.safe_load(poses_file.read_text()) if poses_file.exists() else {}
    furniture = [{**f, 'rect': [round(v * 1000, 1) for v in f['rect']]} for f in p.get('furniture', [])]
    stops = {k: (v['x'] * 1000, v['y'] * 1000) for k, v in p.get('poses', {}).items() if k.startswith('serve_')}
    c['_oneway'] = [(q[0] * 1000, q[1] * 1000, q[2]) for q in (p.get('oneway') or {}).get('path', [])]
    c['_yield'] = [[(q[0] * 1000, q[1] * 1000) for q in y['in'] + y['out']]
                   for y in ((p.get('oneway') or {}).get('yield') or {}).values()]
    return c, furniture, stops


def zone_name(name, oneway=True):
    if oneway and name in ('pickup_1', 'wait_1', 'yield_1'):
        return {'pickup_1': '픽업존', 'wait_1': '대기존', 'yield_1': '양보존'}[name]
    return name.replace('pickup_', '픽업 ')


def zcolor(z):
    return '#%02x%02x%02x' % tuple(int(v * 255) for v in z['color']) if z.get('color') else C_ZONE


def fmt(v):
    return f'{v:g}'


def dim(ax, a, b, at, horizontal=True, text=None, fs=6.5, off=0.0, color=C_DIM):
    """Dimension line from a to b (mm) at x/y `at`, with end ticks and the length in the middle."""
    n = abs(b - a)
    if n < 1e-6:
        return
    label = text if text is not None else fmt(round(n, 1))
    kw = dict(color=color, lw=0.5)
    if horizontal:
        ax.annotate('', (a, at), (b, at), arrowprops=dict(arrowstyle='<->', lw=0.5, color=color, shrinkA=0, shrinkB=0))
        for x in (a, b):
            ax.plot([x, x], [at - 12, at + 12], **kw)
        ax.text((a + b) / 2, at + 10 + off, label, ha='center', va='bottom', fontsize=fs, family=FONT, color=color)
    else:
        ax.annotate('', (at, a), (at, b), arrowprops=dict(arrowstyle='<->', lw=0.5, color=color, shrinkA=0, shrinkB=0))
        for y in (a, b):
            ax.plot([at - 12, at + 12], [y, y], **kw)
        ax.text(at - 10 - off, (a + b) / 2, label, ha='right', va='center', fontsize=fs, family=FONT, color=color,
                rotation=90)


def draw_room(ax, c, furniture, stops, labels=True):
    W, H = c['field']['size']
    t = c['field'].get('wall_thickness', 20)
    # walls (outside the floor) and floor
    ax.add_patch(Rectangle((-t, -t), W + 2 * t, H + 2 * t, fc='#555555', ec='none', zorder=1))
    ax.add_patch(Rectangle((0, 0), W, H, fc='white', ec='black', lw=0.8, zorder=2))
    for x in range(100, int(W), 100):                    # 100 mm grid
        ax.plot([x, x], [0, H], color='#e8e8e8', lw=0.3, zorder=2)
    for y in range(100, int(H), 100):
        ax.plot([0, W], [y, y], color='#e8e8e8', lw=0.3, zorder=2)
    # pickup zones = floor tape
    for name, z in c.get('zones', {}).items():
        x0, y0, x1, y1 = z['rect']
        col = zcolor(z)
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=col, alpha=0.12, ec=col, lw=1.0, ls='--', zorder=3))
        if labels:
            ax.text((x0 + x1) / 2, (y0 + y1) / 2 + 22, zone_name(name, bool(c.get('_oneway'))), ha='center', va='center',
                    fontsize=7, family=FONT, color=col, weight='bold', zorder=6)
            ax.text((x0 + x1) / 2, (y0 + y1) / 2 - 22, f'{fmt(x1 - x0)}×{fmt(y1 - y0)}\n(바닥 테이프)', ha='center',
                    va='center', fontsize=5, family=FONT, color=col, zorder=6)
    P = c.get('_oneway') or []
    if P:                                                # one-way loop: dashed line + arrows
        import math
        ax.plot([q[0] for q in P] + [P[0][0]], [q[1] for q in P] + [P[0][1]], ls='--', color='#22a06b', lw=0.8, zorder=5)
        for k in range(10, len(P), 22):
            x, y, a = P[k]
            ax.annotate('', (x + 30 * math.cos(a), y + 30 * math.sin(a)), (x, y),
                        arrowprops=dict(arrowstyle='->', color='#22a06b', lw=0.9), zorder=5)
        for Y in c.get('_yield') or []:                  # 양보존 길: lower aisle -> 양보존 -> upper aisle
            ax.plot([q[0] for q in Y], [q[1] for q in Y], ls=':', color='#d93333', lw=0.9, zorder=5)
    # the arm, outside the left wall
    arm = c.get('doosan_arm')
    if arm:
        ax.add_patch(Circle(tuple(arm['base']), arm.get('radius', 60), fc=C_ARM, alpha=0.25, ec=C_ARM, lw=0.8, zorder=3))
        if labels:
            ax.text(arm['base'][0], arm['base'][1], '두산\n팔', ha='center', va='center', fontsize=5.5, family=FONT,
                    color=C_ARM, zorder=6)
    # furniture
    for f in furniture:
        x0, y0, x1, y1 = f['rect']
        fc = {'table': C_TABLE, 'seat': C_SEAT, 'back': C_BACK}.get(f['kind'], '#cccccc')
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=fc, ec='#5a3a1a', lw=0.5, zorder=4))
    if labels:
        for name, tb in c['tables'].items():
            cx, cy = tb['center']
            ax.plot([cx - 15, cx + 15], [cy, cy], color='black', lw=0.4, zorder=5)
            ax.plot([cx, cx], [cy - 15, cy + 15], color='black', lw=0.4, zorder=5)
            ax.text(cx, cy + 28, name, ha='center', va='bottom', fontsize=8, family=FONT, weight='bold', zorder=6)
            ax.text(cx, cy - 26, f'({fmt(cx)}, {fmt(cy)})', ha='center', va='top', fontsize=5, family=FONT, zorder=6)
    for k, (x, y) in stops.items():                     # where the robot stops to serve (reference only)
        ax.plot(x, y, 'o', ms=2.2, color=C_STOP, zorder=6)
    return W, H


def walls(r, W, H):
    """Distances (left, right, bottom, top) from the inside faces of the walls to a rect's edges."""
    x0, y0, x1, y1 = r
    return x0, W - x1, y0, H - y1


def page_overview(pdf, c, furniture, stops, cfg_name, png=None):
    W, H = c['field']['size']
    by = {f['name']: f['rect'] for f in furniture}
    tables = c['tables']
    fig = plt.figure(figsize=(A4L[0] / 25.4, A4L[1] / 25.4))
    fig.text(0.04, 0.955, '핑키 서빙 카페 배치 — 바깥 벽 기준 테이블 위치 (단위 mm)', fontsize=14, family=FONT,
             weight='bold', va='top')
    fig.text(0.04, 0.915, f'바닥 안쪽 {fmt(W)} × {fmt(H)} · 거리는 벽 안쪽 면 ~ 테이블 가장자리 · 원점 = 왼쪽 아래 모서리 · '
                          f'원본 {cfg_name}', fontsize=7.5, family=FONT, va='top', color='#444444')
    ax = fig.add_axes([0.04, 0.33, 0.70, 0.56])
    ax.set_aspect('equal')
    ax.axis('off')
    ax.set_xlim(-260, W + 150)
    ax.set_ylim(-170, H + 60)
    draw_room(ax, c, furniture, stops, labels=False)
    tw, td = c['furniture']['table']['size'][:2]
    for name, tb in tables.items():                       # name + four wall distances on every table
        r = by.get(f'{name}_table')
        if not r:
            continue
        cx, cy = tb['center']
        L, R, B, T = walls(r, W, H)
        ax.text(cx, cy + 34, name, ha='center', va='center', fontsize=10, family=FONT, weight='bold', zorder=7)
        ax.text(cx, cy - 6, f'←{fmt(L)}  {fmt(R)}→', ha='center', va='center', fontsize=5.6, family=FONT, zorder=7)
        ax.text(cx, cy - 38, f'↑{fmt(T)}  ↓{fmt(B)}', ha='center', va='center', fontsize=5.6, family=FONT, zorder=7)
    for name, z in c.get('zones', {}).items():
        x0, y0, x1, y1 = z['rect']
        ax.text((x0 + x1) / 2, (y0 + y1) / 2, zone_name(name, bool(c.get('_oneway'))), ha='center', va='center', fontsize=7,
                family=FONT, color=zcolor(z), weight='bold', zorder=7)
    arm = c.get('doosan_arm')
    if arm:
        ax.text(arm['base'][0], arm['base'][1], '팔', ha='center', va='center', fontsize=6, family=FONT, color=C_ARM)
    # chains: x along the bottom, y on the right
    xs = sorted({v for n in tables for v in (by[f'{n}_table'][0], by[f'{n}_table'][2]) if f'{n}_table' in by})
    chain = sorted({0.0, *xs, float(W)})          # a table against a wall: no zero-length piece
    for a, b in zip(chain, chain[1:]):
        dim(ax, a, b, -60, True, fs=6)
    dim(ax, 0, W, -135, True, f'가로 {fmt(W)}', fs=7)
    ys = sorted({v for n in tables for v in (by[f'{n}_table'][1], by[f'{n}_table'][3]) if f'{n}_table' in by})
    chain = sorted({0.0, *ys, float(H)})
    rows_y = [(by[f'{n}_table'][1], by[f'{n}_table'][3]) for n in tables if f'{n}_table' in by]
    for a, b in zip(chain, chain[1:]):
        aisle = 0 < a and b < H and not any(y0 <= (a + b) / 2 <= y1 for y0, y1 in rows_y)
        dim(ax, a, b, W + 60, False, fmt(b - a) + (' 통로' if aisle else ''), fs=6, off=-55)
    dim(ax, 0, H, -215, False, f'세로 {fmt(H)}', fs=7)
    # legend
    lx, ly = 0.77, 0.86
    fu = c['furniture']
    chairs = 'chair_seat' in fu
    legend = [(C_TABLE, '테이블 ' + '×'.join(fmt(v) for v in fu['table']['size'][:2]) + f', 높이 {fmt(fu["table"]["size"][2])}')]
    if chairs:
        legend += [(C_SEAT, '의자 ' + '×'.join(fmt(v) for v in fu['chair_seat']['size'][:2])),
                   (C_BACK, f'등받이 {fmt(fu["chair_back"]["thickness"])}')]
    if c.get('_oneway'):
        legend += [(zcolor(z), f'{zone_name(n)} (바닥 테이프)') for n, z in c.get('zones', {}).items()]
        legend += [('#22a06b', '일방통행 동선 (화살표 방향)'), (C_STOP, '서빙 정지 위치 (참고)')]
    else:
        legend += [(C_ZONE, '픽업존 (바닥 테이프)'), (C_STOP, '서빙 정지 위치 (참고)')]
    for i, (col, text) in enumerate(legend):
        y = ly - i * 0.032
        fig.patches.append(Rectangle((lx, y - 0.009), 0.012, 0.018, fc=col, ec='#555555', lw=0.3,
                                     transform=fig.transFigure, figure=fig))
        fig.text(lx + 0.018, y, text, fontsize=7, family=FONT, va='center')
    nl = len(legend)
    fig.text(lx, ly - nl * 0.032 - 0.01, '표기: ←왼쪽 벽까지  오른쪽 벽까지→\n         ↑위쪽 벽까지  ↓아래쪽 벽까지',
             fontsize=6.5, family=FONT, va='top', color='#333333')
    notes = (f'테이블 사이: 가로 {fmt(xs[2] - xs[1]) if len(xs) > 3 else "-"}'
             f'\n통로(세로) 폭: {fmt(ys[2] - ys[1]) if len(ys) > 3 else "-"}')
    if chairs:
        notes += (f'\n테이블 ~ 의자: {fmt(fu["chair_gap"])}'
                  f'\n왼쪽 열 의자 ~ 오른쪽 열 의자: '
                  f'{fmt(by["T4_chairL_seat"][0] - by["T1_chairR_seat"][2]) if "T4_chairL_seat" in by else "-"}')
    fig.text(lx, ly - nl * 0.032 - 0.085, notes,
             fontsize=6.5, family=FONT, va='top', color='#333333')
    # the table of distances
    tab = fig.add_axes([0.04, 0.03, 0.92, 0.27])
    tab.axis('off')
    tab.set_xlim(0, 100)
    tab.set_ylim(100, 0)
    head = ['', '중심 (x, y)', '왼쪽 벽', '오른쪽 벽', '아래 벽', '위 벽', '의자 포함 왼쪽 벽', '의자 포함 오른쪽 벽', '서빙 쪽']
    cols = [0, 6, 18, 27, 36, 45, 54, 68, 83]
    if not chairs:
        head = head[:6] + ['서빙 쪽']
        cols = [0, 8, 22, 34, 46, 58, 70]
    rows = []
    for name in sorted(tables):
        r = by.get(f'{name}_table')
        if not r:
            continue
        L, R, B, T = walls(r, W, H)
        lc, rc = by.get(f'{name}_chairL_seat', r), by.get(f'{name}_chairR_seat', r)
        side = tables[name].get('serve_side') or tables[name].get('aisle')
        side = ' · '.join({'down': '아래 통로', 'up': '위 통로', 'lo': '아래 통로 (동쪽으로)', 'hi': '위 통로 (서쪽으로)',
                                'uturn': 'U턴 (벽 쪽)'}.get(v, v)
                          for v in (side if isinstance(side, list) else [side]))
        cx, cy = tables[name]['center']
        rows.append([name, f'({fmt(cx)}, {fmt(cy)})', fmt(L), fmt(R), fmt(B), fmt(T)]
                    + ([fmt(lc[0]), fmt(W - rc[2])] if chairs else []) + [side])
    for name, z in c.get('zones', {}).items():
        L, R, B, T = walls(z['rect'], W, H)
        rows.append([zone_name(name, bool(c.get('_oneway'))), f'{fmt(z["rect"][2] - z["rect"][0])}×{fmt(z["rect"][3] - z["rect"][1])} 테이프',
                     fmt(L), fmt(R), fmt(B), fmt(T)] + (['', ''] if chairs else []) + ['두 통로 사이 (가운데 줄)' if name.startswith('yield') else '왼쪽 벽에 붙임'])
    if arm:
        rows.append(['팔 받침', f'중심 ({fmt(arm["base"][0])}, {fmt(arm["base"][1])})', f'벽 밖 {fmt(-arm["base"][0])}', '',
                     fmt(arm['base'][1]), fmt(H - arm['base'][1])] + (['', ''] if chairs else []) + ['중심까지 거리'])
    lh = 100 / (len(rows) + 1.6)
    for k, cell in enumerate(head):
        tab.text(cols[k], lh * 0.6, cell, fontsize=7, family=FONT, weight='bold', va='center')
    tab.plot([0, 100], [lh * 1.2, lh * 1.2], color='#999999', lw=0.5)
    for i, row in enumerate(rows):
        y = lh * (i + 1.75)
        if i % 2 == 0:
            tab.add_patch(Rectangle((0, y - lh / 2), 100, lh, fc='#f5f5f5', ec='none', zorder=0))
        for k, cell in enumerate(row):
            tab.text(cols[k], y, cell, fontsize=7, family=FONT, va='center', weight='bold' if k == 0 else 'normal')
    if png:
        fig.savefig(png, dpi=200)
    pdf.savefig(fig)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-c', '--config', default=None, help='cafe_layout.yaml (default: the package one)')
    ap.add_argument('-o', '--output', default=None, help='PDF path (default: docs/cafe_build_plan.pdf)')
    a = ap.parse_args()
    cfg = Path(a.config) if a.config else Path(LAYOUT)
    c, furniture, stops = load(cfg)
    docs = PKG_DIR.parents[1] / 'docs'
    out = Path(a.output) if a.output else docs / 'cafe_build_plan.pdf'
    png = (docs / 'assets' / 'cafe_build_plan.png') if not a.output else out.with_suffix('.png')
    out.parent.mkdir(parents=True, exist_ok=True)
    png.parent.mkdir(parents=True, exist_ok=True)
    with PdfPages(out) as pdf:
        page_overview(pdf, c, furniture, stops, cfg.name, png)
    print(f'카페 배치: {out} · 그림: {png}')


if __name__ == '__main__':
    main()
