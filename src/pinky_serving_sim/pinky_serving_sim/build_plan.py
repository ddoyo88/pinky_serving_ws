#!/usr/bin/env python3
"""카페 제작 도면: the floor plan of config/cafe_layout.yaml with every size and position needed to build the
real cafe (floor, tables, chairs, pickup-zone tape, the arm), measured from the inside bottom-left corner.

    ros2 run pinky_serving_sim build_plan        # -> docs/cafe_build_plan.pdf (A4 가로 2쪽) + docs/assets/cafe_build_plan.png

Page 1 is drawn at 1 : 10 when printed at 100 % ("actual size") — check the 100 mm bar with a ruler.
Page 2: coordinates of every piece, a detail of one table set, and the serving stops.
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
SCALE = 10.0               # page 1: 1 : 10
C_TABLE, C_SEAT, C_BACK = '#d9b48f', '#efdcc4', '#8a5a2b'
C_ZONE, C_ARM, C_STOP, C_DIM = '#2f8be6', '#7b61ff', '#ff4f9a', '#333333'


def load(cfg):
    c = yaml.safe_load(Path(cfg).read_text())
    poses_file = Path(cfg).with_name('poses.yaml')
    p = yaml.safe_load(poses_file.read_text()) if poses_file.exists() else {}
    furniture = [{**f, 'rect': [round(v * 1000, 1) for v in f['rect']]} for f in p.get('furniture', [])]
    stops = {k: (v['x'] * 1000, v['y'] * 1000) for k, v in p.get('poses', {}).items() if k.startswith('serve_')}
    return c, furniture, stops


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
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, fc=C_ZONE, alpha=0.12, ec=C_ZONE, lw=1.0, ls='--', zorder=3))
        if labels:
            ax.text((x0 + x1) / 2, (y0 + y1) / 2 + 22, name.replace('pickup_', '픽업 '), ha='center', va='center',
                    fontsize=7, family=FONT, color=C_ZONE, weight='bold', zorder=6)
            ax.text((x0 + x1) / 2, (y0 + y1) / 2 - 22, f'{fmt(x1 - x0)}×{fmt(y1 - y0)}\n(바닥 테이프)', ha='center',
                    va='center', fontsize=5, family=FONT, color=C_ZONE, zorder=6)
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


def page_plan(pdf, c, furniture, stops, cfg_name, png=None):
    W, H = c['field']['size']
    fig = plt.figure(figsize=(A4L[0] / 25.4, A4L[1] / 25.4))
    # data box (mm of the cafe) placed so that 10 cafe-mm = 1 paper-mm
    x_lo, x_hi, y_lo, y_hi = -330.0, W + 330.0, -330.0, H + 200.0
    left, bottom = 14.0, 24.0                           # paper mm
    w, h = (x_hi - x_lo) / SCALE, (y_hi - y_lo) / SCALE
    ax = fig.add_axes([left / A4L[0], bottom / A4L[1], w / A4L[0], h / A4L[1]])
    ax.set_xlim(x_lo, x_hi)
    ax.set_ylim(y_lo, y_hi)
    ax.set_aspect('equal')
    ax.axis('off')
    draw_room(ax, c, furniture, stops)
    tables = c['tables']
    tw, td = c['furniture']['table']['size'][:2]
    # outer sizes
    dim(ax, 0, W, -170, True, f'바닥 안쪽 가로 {fmt(W)}', fs=7.5)
    dim(ax, 0, H, -265, False, f'바닥 안쪽 세로 {fmt(H)}', fs=7.5)
    # x chain (left wall -> table columns -> right wall), along the bottom
    xs = sorted({round(cx - tw / 2, 1) for cx, _ in (t['center'] for t in tables.values())}
                | {round(cx + tw / 2, 1) for cx, _ in (t['center'] for t in tables.values())})
    chain = [0.0] + xs + [float(W)]
    for a, b in zip(chain, chain[1:]):
        dim(ax, a, b, -80, True, fs=6)
    # y chain (bottom wall -> table rows -> top wall), on the right
    ys = sorted({round(cy - td / 2, 1) for _, cy in (t['center'] for t in tables.values())}
                | {round(cy + td / 2, 1) for _, cy in (t['center'] for t in tables.values())})
    chain = [0.0] + ys + [float(H)]
    for i, (a, b) in enumerate(zip(chain, chain[1:])):
        dim(ax, a, b, W + 95, False, fs=6, off=-60)
        if i % 2 == 0 and 0 < i < len(chain) - 2:            # table, aisle, table, aisle, table
            ax.text(W + 150, (a + b) / 2, '통로', ha='left', va='center', fontsize=6, family=FONT, rotation=90,
                    color='#777777')
    # pickup zones: y positions on the left (outside), x size on top of the upper one
    for name, z in c.get('zones', {}).items():
        x0, y0, x1, y1 = z['rect']
        dim(ax, y0, y1, -60, False, fs=5.5, off=-40)
    zs = sorted(c.get('zones', {}).values(), key=lambda z: z['rect'][1])
    if zs:
        dim(ax, 0, zs[0]['rect'][1], -60, False, fs=5.5, off=-40)
        for za, zb in zip(zs, zs[1:]):
            dim(ax, za['rect'][3], zb['rect'][1], -60, False, fs=5.5, off=-40)
        dim(ax, zs[-1]['rect'][3], H, -60, False, fs=5.5, off=-40)
        x0, _, x1, y1 = zs[-1]['rect']
        dim(ax, x0, x1, y1 + 30, True, fs=5.5)
    arm = c.get('doosan_arm')
    if arm:
        ax.text(arm['base'][0], arm['base'][1] - 85, f'팔 중심\n벽 밖 {fmt(-arm["base"][0])}\ny {fmt(arm["base"][1])}',
                ha='center', va='top', fontsize=4.8, family=FONT, color=C_ARM)
    # origin
    ax.annotate('원점 (0, 0)\n바닥 안쪽 왼쪽 아래', (0, 0), (-320, -150), fontsize=5.5, family=FONT,
                arrowprops=dict(arrowstyle='->', lw=0.5), va='bottom')
    ax.annotate('', (180, 0), (0, 0), arrowprops=dict(arrowstyle='->', lw=0.9, color='red'))
    ax.annotate('', (0, 180), (0, 0), arrowprops=dict(arrowstyle='->', lw=0.9, color='green'))
    ax.text(190, 8, 'x', color='red', fontsize=6)
    ax.text(8, 190, 'y', color='green', fontsize=6)
    # title, legend, scale bar
    fig.text(14 / A4L[0], 1 - 9 / A4L[1], '핑키 서빙 카페 제작 도면 — 크기 · 배치 (단위 mm)', fontsize=13, family=FONT,
             weight='bold', va='top')
    fig.text(14 / A4L[0], 1 - 16 / A4L[1],
             f'원본 {cfg_name} · 좌표는 바닥 안쪽 왼쪽 아래 모서리에서 (x 오른쪽, y 위쪽) · 회색 = 벽(두께 '
             f'{fmt(c["field"].get("wall_thickness", 20))}, 시뮬 가정값) · 격자 100 · A4 가로 100 % 인쇄 시 1 : 10',
             fontsize=6.5, family=FONT, va='top', color='#444444')
    lx, ly = 222.0, 25.0                                       # legend (paper mm)
    items = [(C_TABLE, '테이블 ' + '×'.join(fmt(v) for v in c['furniture']['table']['size']) + ' (가로×세로×높이)'),
             (C_SEAT, '의자 좌석 ' + '×'.join(fmt(v) for v in c['furniture']['chair_seat']['size'])),
             (C_BACK, f'등받이 두께 {fmt(c["furniture"]["chair_back"]["thickness"])} · 높이 '
                      f'{fmt(c["furniture"]["chair_back"]["height"])}'),
             (C_ZONE, '픽업존 (바닥 테이프, 로봇이 후진 주차)'),
             (C_STOP, '서빙 정지 위치 (참고, 로봇 중심)')]
    for i, (col, text) in enumerate(items):
        y = ly - i * 3.3
        fig.patches.append(Rectangle(((lx) / A4L[0], (y - 1.0) / A4L[1]), 3 / A4L[0], 2.2 / A4L[1], fc=col, ec='#555555',
                                     lw=0.3, transform=fig.transFigure, figure=fig))
        fig.text((lx + 4.5) / A4L[0], y / A4L[1], text, fontsize=5.8, family=FONT, va='center')
    sb_x, sb_y = 14.0, 8.0                                    # 100 mm of cafe = 10 mm of paper
    fig.add_artist(plt.Line2D([sb_x / A4L[0], (sb_x + 10) / A4L[0]], [sb_y / A4L[1]] * 2, color='black', lw=1.5,
                              transform=fig.transFigure))
    fig.text((sb_x + 12) / A4L[0], sb_y / A4L[1], '= 실제 100 mm (종이 10 mm, 1:10 확인용)', fontsize=5.8, family=FONT,
             va='center')
    fig.text(1 - 8 / A4L[0], 6 / A4L[1], '1 / 2', fontsize=6, ha='right', family=FONT)
    if png:
        fig.savefig(png, dpi=220)
    pdf.savefig(fig)
    plt.close(fig)


def page_table(pdf, c, furniture, stops):
    fig = plt.figure(figsize=(A4L[0] / 25.4, A4L[1] / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4L[0])
    ax.set_ylim(A4L[1], 0)
    ax.axis('off')
    ax.text(14, 12, '좌표표 · 테이블 한 세트 상세 (단위 mm, 원점 = 바닥 안쪽 왼쪽 아래)', fontsize=12, family=FONT,
            weight='bold')

    def table(x, y, rows, widths, fs=6.5, head=True):
        for r, row in enumerate(rows):
            cx = x
            for k, (cell, wdt) in enumerate(zip(row, widths)):
                ax.text(cx, y + r * 4.6, cell, fontsize=fs, family=FONT, va='center',
                        weight='bold' if head and r == 0 else 'normal')
                cx += wdt
            if r == 0 and head:
                ax.plot([x, x + sum(widths)], [y + 2.4, y + 2.4], color='#999999', lw=0.4)
        return y + len(rows) * 4.6

    by_name = {f['name']: f['rect'] for f in furniture}
    rows = [('테이블', '중심 (x, y)', '테이블 x 범위', '테이블 y 범위', '왼쪽 의자 x', '오른쪽 의자 x', '의자 y', '서빙 쪽')]
    for name in sorted(c['tables']):
        tb = c['tables'][name]
        r = by_name.get(f'{name}_table', [0, 0, 0, 0])
        lc = by_name.get(f'{name}_chairL_seat', [0, 0, 0, 0])
        rc = by_name.get(f'{name}_chairR_seat', [0, 0, 0, 0])
        side = tb.get('serve_side')
        side = ' · '.join({'down': '아래 통로', 'up': '위 통로'}.get(s, s) for s in (side if isinstance(side, list) else [side]))
        rows.append((name, f'({fmt(tb["center"][0])}, {fmt(tb["center"][1])})', f'{fmt(r[0])} ~ {fmt(r[2])}',
                     f'{fmt(r[1])} ~ {fmt(r[3])}', f'{fmt(lc[0])} ~ {fmt(lc[2])}', f'{fmt(rc[0])} ~ {fmt(rc[2])}',
                     f'{fmt(lc[1])} ~ {fmt(lc[3])}', side))
    y = table(14, 24, rows, [16, 26, 28, 28, 28, 28, 24, 30])
    ax.text(14, y + 2, '의자 x 범위는 등받이까지 포함 (등받이는 바깥 면에 붙음). 테이블과 의자 사이 '
                       f'{fmt(c["furniture"]["chair_gap"])}.', fontsize=5.8, family=FONT, color='#555555')

    rows = [('바닥 표시 · 기타', 'x 범위', 'y 범위', '크기', '메모')]
    for name, z in c.get('zones', {}).items():
        x0, y0, x1, y1 = z['rect']
        rows.append((name.replace('pickup_', '픽업 '), f'{fmt(x0)} ~ {fmt(x1)}', f'{fmt(y0)} ~ {fmt(y1)}',
                     f'{fmt(x1 - x0)} × {fmt(y1 - y0)}', '왼쪽 벽에 붙임, 중심 = 통로 줄'))
    arm = c.get('doosan_arm')
    if arm:
        rows.append(('두산 팔 받침 중심', f'{fmt(arm["base"][0])} (벽 밖)', f'{fmt(arm["base"][1])}',
                     f'반지름 {fmt(arm.get("radius", 60))}', '두 픽업존 가운데 맞은편'))
    rows.append(('바닥', f'0 ~ {fmt(c["field"]["size"][0])}', f'0 ~ {fmt(c["field"]["size"][1])}',
                 f'{fmt(c["field"]["size"][0])} × {fmt(c["field"]["size"][1])}',
                 f'벽 높이 {fmt(c["field"].get("wall_height", 200))}'))
    y = table(14, y + 12, rows, [34, 30, 26, 26, 60])

    rows = [('서빙 정지 위치 (로봇 중심, 참고)', 'x', 'y')]
    for k in sorted(stops):
        rows.append((k.replace('serve_', '').replace('_up', ' (위 통로)'), fmt(round(stops[k][0])), fmt(round(stops[k][1]))))
    table(14, y + 10, rows, [46, 16, 16], fs=6)
    ax.text(14, A4L[1] - 14, '제작 순서 제안: ① 바닥 판 1800×1200 + 벽 → ② 원점(왼쪽 아래)에서 줄자로 테이블 x 범위 · y 범위를 '
                             '표시 → ③ 테이블 놓고 의자 간격 맞춤 → ④ 픽업존 테이프 → ⑤ 팔 받침. 다 놓은 뒤 실제 위치를 재서 '
                             'cafe_layout.yaml에 넣고 generate (위치가 바뀌면 이 도면도 다시 만들어짐).',
            fontsize=6, family=FONT, color='#333333', wrap=True)

    # detail of one table set at 1 : 2
    t = c['furniture']['table']['size']
    s = c['furniture']['chair_seat']['size']
    b = c['furniture']['chair_back']
    g = c['furniture']['chair_gap']
    sub = fig.add_axes([150 / A4L[0], 28 / A4L[1], 130 / A4L[0], 84 / A4L[1]])
    sub.set_aspect('equal')
    sub.axis('off')
    tw, td = t[0], t[1]
    sw, sd = s[0], s[1]
    parts = [((-tw / 2, -td / 2), tw, td, C_TABLE),
             ((-tw / 2 - g - sw, -sd / 2), sw, sd, C_SEAT), ((-tw / 2 - g - sw, -sd / 2), b['thickness'], sd, C_BACK),
             ((tw / 2 + g, -sd / 2), sw, sd, C_SEAT), ((tw / 2 + g + sw - b['thickness'], -sd / 2), b['thickness'], sd, C_BACK)]
    for xy, w, h, col in parts:
        sub.add_patch(Rectangle(xy, w, h, fc=col, ec='#5a3a1a', lw=0.6))
    full = tw / 2 + g + sw
    sub.set_xlim(-full - 40, full + 40)
    sub.set_ylim(-td / 2 - 75, td / 2 + 55)
    dim(sub, -tw / 2, tw / 2, td / 2 + 14, True, f'테이블 {fmt(tw)}', fs=6)
    dim(sub, -td / 2, td / 2, -full - 18, False, f'{fmt(td)}', fs=6)
    dim(sub, -full, -tw / 2 - g, -td / 2 - 22, True, f'의자 {fmt(sw)}', fs=5.5)
    dim(sub, -tw / 2 - g, -tw / 2, -td / 2 - 22, True, f'{fmt(g)}', fs=5.5, off=10)
    dim(sub, -full, -full + b['thickness'], -td / 2 - 50, True, f'등받이 {fmt(b["thickness"])}', fs=5.5)
    dim(sub, -sd / 2, sd / 2, full + 22, False, f'{fmt(sd)}', fs=5.5, off=-30)
    dim(sub, -full, full, -td / 2 - 64, True, f'한 세트 전체 {fmt(2 * full)}', fs=6)
    sub.text(0, 0, '테이블', ha='center', va='center', fontsize=6, family=FONT)
    fig.text(150 / A4L[0], 1 - 96 / A4L[1], f'테이블 한 세트 (위에서 본 모습) — 높이: 테이블 {fmt(t[2])}, 좌석 {fmt(s[2])}, '
                                             f'등받이 {fmt(b["height"])}', fontsize=7, family=FONT)
    fig.text(1 - 8 / A4L[0], 6 / A4L[1], '2 / 2', fontsize=6, ha='right', family=FONT)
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
        page_plan(pdf, c, furniture, stops, cfg.name, png)
        page_table(pdf, c, furniture, stops)
    print(f'제작 도면: {out} (A4 가로 2쪽, 1쪽 = 1:10) · 그림: {png}')


if __name__ == '__main__':
    main()
