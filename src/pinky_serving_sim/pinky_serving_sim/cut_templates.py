#!/usr/bin/env python3
"""A4 cutting templates (1:1) for the cafe furniture in config/cafe_layout.yaml.

Every face of the table box, the chair seat box and the chair back is drawn at real size; lay the
printed page on the board, trace or cut along the solid line. Print at 100 % ("actual size", no
fit-to-page) and check the 100 mm scale bar on each page with a ruler.

    ros2 run pinky_serving_sim cut_templates                 # -> docs/cut_templates.pdf
    ros2 run pinky_serving_sim cut_templates -o /tmp/x.pdf
"""
import argparse
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from matplotlib.backends.backend_pdf import PdfPages  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

from .layout import LAYOUT, PKG_DIR  # noqa: E402

A4 = (210.0, 297.0)          # mm
MARGIN = 10.0                # printers do not print to the edge
GAP = 8.0                    # between pieces (room for the label and the saw)
FONT_FILES = ['/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
              '/usr/share/fonts/truetype/nanum/NanumGothic.ttf']


def korean_font():
    """Register a font with Hangul and return its family name."""
    from matplotlib import font_manager
    for f in FONT_FILES:
        if Path(f).exists():
            font_manager.fontManager.addfont(f)
            return font_manager.FontProperties(fname=f).get_name()
    return 'sans-serif'


FONT = korean_font()
plt.rcParams['pdf.fonttype'] = 3        # Type 3 glyphs: the CJK font is CFF (OpenType), Type 42 would embed it wrongly


def pieces(c):
    """(name, width, height, how many per item, item count, note) for every face, mm."""
    t = c['furniture']['table']['size']            # x, y, height
    n_tables = len(c['tables'])
    tables = [
        ('테이블 윗면', t[0], t[1], 1, n_tables, '위'),
        ('테이블 옆면 (긴 쪽)', t[0], t[2], 2, n_tables, '앞 · 뒤'),
        ('테이블 옆면 (짧은 쪽)', t[1], t[2], 2, n_tables, '왼 · 오른'),
    ]
    if 'chair_seat' not in c['furniture']:         # tables only
        return tables
    s = c['furniture']['chair_seat']['size']
    b = c['furniture']['chair_back']
    n_chairs = 2 * n_tables                        # one chair left and right of every table
    bw = s[1]                                      # back is as wide as the seat (y)
    return tables + [
        ('의자 좌석 윗면', s[0], s[1], 1, n_chairs, '위'),
        ('의자 좌석 옆면 (긴 쪽)', s[0], s[2], 2, n_chairs, '앞 · 뒤'),
        ('의자 좌석 옆면 (짧은 쪽)', s[1], s[2], 2, n_chairs, '왼 · 오른 (등받이 붙는 쪽 포함)'),
        ('의자 등받이 판', bw, b['height'], 2, n_chairs, '안 · 바깥'),
        ('의자 등받이 옆', b['thickness'], b['height'], 2, n_chairs, f'두께 {b["thickness"]}'),
        ('의자 등받이 윗면', b['thickness'], bw, 1, n_chairs, f'두께 {b["thickness"]}'),
    ]


def pack(items, w, h):
    """Shelf packing: pages of [(item, x, y)] with y measured down from the top of the area."""
    pages, page, x, y, shelf = [], [], 0.0, 0.0, 0.0
    label = 12.0                                    # text under each piece
    for it in sorted(items, key=lambda i: -i[2]):
        pw, ph = it[1], it[2] + label
        if pw > w or ph > h:
            raise ValueError(f'{it[0]} {it[1]}×{it[2]} mm 가 A4에 안 들어감')
        if x + pw > w:                              # next shelf
            x, y, shelf = 0.0, y + shelf + GAP, 0.0
        if y + ph > h:                              # next page
            pages.append(page)
            page, x, y, shelf = [], 0.0, 0.0, 0.0
        page.append((it, x, y))
        x += pw + GAP
        shelf = max(shelf, ph)
    if page:
        pages.append(page)
    return pages


def new_page():
    fig = plt.figure(figsize=(A4[0] / 25.4, A4[1] / 25.4))
    ax = fig.add_axes([0, 0, 1, 1])
    ax.set_xlim(0, A4[0])
    ax.set_ylim(A4[1], 0)                           # mm, y down like the page
    ax.axis('off')
    return fig, ax


def scale_bar(ax, page, total):
    y = A4[1] - 6
    ax.plot([MARGIN, MARGIN + 100], [y, y], color='k', lw=1.2)
    for k in range(11):
        ax.plot([MARGIN + 10 * k] * 2, [y, y - (3 if k % 5 else 4.5)], color='k', lw=0.6)
    ax.text(MARGIN + 103, y, '← 100 mm: 자로 재서 맞는지 확인 (100 % 실제 크기로 인쇄)',
            fontsize=6.5, family=FONT, va='center')
    ax.text(A4[0] - MARGIN, y, f'{page} / {total}', fontsize=7, family=FONT, va='center', ha='right')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-c', '--config', default=None, help='cafe_layout.yaml (default: the package one)')
    ap.add_argument('-o', '--output', default=None, help='PDF path (default: docs/cut_templates.pdf)')
    a = ap.parse_args()
    cfg = Path(a.config) if a.config else Path(LAYOUT)
    c = yaml.safe_load(cfg.read_text())
    out = Path(a.output) if a.output else PKG_DIR.parents[1] / 'docs' / 'cut_templates.pdf'
    items = pieces(c)
    w, h = A4[0] - 2 * MARGIN, A4[1] - 2 * MARGIN - 10     # bottom strip for the scale bar
    pages = pack(items, w, h)
    total = len(pages) + 1
    out.parent.mkdir(parents=True, exist_ok=True)
    with PdfPages(out) as pdf:
        # page 1: what to cut, how many
        fig, ax = new_page()
        ax.text(MARGIN, 22, '핑키 서빙 카페 가구 자르기 본 (1 : 1)', fontsize=15, family=FONT, weight='bold')
        ax.text(MARGIN, 32, f'원본: {cfg.name} (단위 mm). 판 두께는 넣지 않음 — 옆면을 윗면 둘레에 붙이면 '
                            '두께만큼 커지니, 두께 t 판이면 긴 옆면을 2t 줄이거나 윗면을 옆면 안쪽에 넣으세요.',
                fontsize=7, family=FONT, wrap=True)
        rows = [('부품', '크기 (가로 × 세로)', '1개당', '개수', '합계')]
        for name, pw, ph, per, n, note in items:
            rows.append((f'{name} ({note})', f'{pw:g} × {ph:g}', f'{per}', f'{n}', f'{per * n}'))
        xs = [MARGIN, MARGIN + 92, MARGIN + 132, MARGIN + 150, MARGIN + 168]
        for r, row in enumerate(rows):
            y = 48 + r * 8
            for x, cell in zip(xs, row):
                ax.text(x, y, cell, fontsize=7.5, family=FONT, weight='bold' if r == 0 else 'normal')
        ax.plot([MARGIN, A4[0] - MARGIN], [50, 50], color='k', lw=0.5)
        n_t, n_c = len(c['tables']), 2 * len(c['tables'])
        t = c['furniture']['table']['size']
        y0 = 48 + len(rows) * 8 + 8
        notes = [f'테이블 {n_t}개: {t[0]} × {t[1]}, 높이 {t[2]} (막힌 상자, 바닥면 없음)']
        if 'chair_seat' in c['furniture']:
            s, b = c['furniture']['chair_seat']['size'], c['furniture']['chair_back']
            notes += [
                f'의자 {n_c}개 (테이블마다 왼쪽 · 오른쪽 1개씩): 좌석 {s[0]} × {s[1]}, 높이 {s[2]}',
                f'   등받이: 두께 {b["thickness"]} × 폭 {s[1]} × 높이 {b["height"]}, 좌석의 테이블 반대쪽 바깥면에 붙임',
                f'   테이블 옆면 ~ 의자 좌석 간격 {c["furniture"]["chair_gap"]} mm']
        notes += [
            '라이다(바닥에서 약 125 mm)가 보도록 옆면은 막아 주세요 (다리만 있는 테이블은 라이다가 못 봄).',
            '인쇄: "실제 크기" / 배율 100 %, "페이지에 맞춤" 끄기. 각 쪽 아래 100 mm 눈금을 자로 확인.',
            '실선을 따라 자르기. 여러 개 필요한 부품은 한 장을 본으로 대고 그려서 자르면 됨.',
        ]
        for k, line in enumerate(notes):
            ax.text(MARGIN, y0 + k * 7, line, fontsize=7.5, family=FONT)
        scale_bar(ax, 1, total)
        pdf.savefig(fig)
        plt.close(fig)
        for p, page in enumerate(pages, start=2):
            fig, ax = new_page()
            for (name, pw, ph, per, n, note), x, y in page:
                X, Y = MARGIN + x, MARGIN + y
                ax.add_patch(Rectangle((X, Y), pw, ph, fill=False, lw=0.8, ec='k'))
                # corner ticks outside the cut line (help when tracing)
                for cx, cy in ((X, Y), (X + pw, Y), (X, Y + ph), (X + pw, Y + ph)):
                    ax.plot([cx - 3, cx + 3], [cy, cy], color='0.5', lw=0.3)
                    ax.plot([cx, cx], [cy - 3, cy + 3], color='0.5', lw=0.3)
                big = pw >= 40
                ax.text(X + pw / 2, Y + ph / 2, f'{name}\n{pw:g} × {ph:g} mm' if big else f'{pw:g}×{ph:g}',
                        fontsize=8 if big else 5.5, family=FONT, ha='center', va='center',
                        rotation=0 if big else 90)
                ax.text(X, Y + ph + 4.5, f'{note} · 1개당 {per} · 총 {per * n}개', fontsize=5.5, family=FONT,
                        va='center')
            scale_bar(ax, p, total)
            pdf.savefig(fig)
            plt.close(fig)
    print(f'{out}  ({total} pages, A4, 1:1)')


if __name__ == '__main__':
    main()
