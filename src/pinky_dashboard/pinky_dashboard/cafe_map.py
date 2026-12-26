"""Cafe map for the 관제 tab: Nav2 map image + layout (tables, zones) + named poses + footprint.

Everything comes from pinky_serving_sim's installed files (generated from cafe_layout.yaml),
so the page always matches the map Nav2 uses.
"""
import math
import os
from pathlib import Path

import cv2

import yaml


FILES = ('maps/cafe.yaml', 'maps/cafe.pgm', 'config/cafe_layout.yaml', 'config/poses.yaml',
         'params/cafe_nav2_params.yaml')


def _share(share=None):
    if share is None:
        from ament_index_python.packages import get_package_share_directory
        share = get_package_share_directory('pinky_serving_sim')
    return Path(share)


def stamp(share=None):
    """Changes whenever one of the map's source files changes (mtime + size, links followed)."""
    try:
        share = _share(share)
        return '-'.join(f'{int(st.st_mtime_ns)}:{st.st_size}' for st in (os.stat(share / f) for f in FILES))
    except Exception:
        return None


def load(share=None):
    share = _share(share)
    meta = yaml.safe_load((share / 'maps' / 'cafe.yaml').read_text())
    image = cv2.imread(str(share / 'maps' / meta['image']), cv2.IMREAD_GRAYSCALE)
    if image is None:
        raise RuntimeError(f'지도 이미지를 못 읽음: {share / "maps" / meta["image"]}')
    if meta.get('negate'):
        image = 255 - image
    ok, png = cv2.imencode('.png', image)

    layout = yaml.safe_load((share / 'config' / 'cafe_layout.yaml').read_text())
    tsize = [v / 1000 for v in layout['furniture']['table']['size'][:2]]
    tables = [{'name': n, 'x': t['center'][0] / 1000, 'y': t['center'][1] / 1000, 'w': tsize[0], 'h': tsize[1]}
              for n, t in layout['tables'].items()]
    def corners(z):
        # zone outline (m): rect turned by yaw (deg) about its centre (tilted pickup zones, 2026-12-23)
        x0, y0, x1, y1 = (v / 1000 for v in z['rect'])
        a = math.radians(z.get('yaw', 0)); c, sn = math.cos(a), math.sin(a)
        cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
        return [[round(cx + c * u - sn * w, 4), round(cy + sn * u + c * w, 4)]
                for u, w in (((x0 - x1) / 2, (y0 - y1) / 2), ((x1 - x0) / 2, (y0 - y1) / 2),
                             ((x1 - x0) / 2, (y1 - y0) / 2), ((x0 - x1) / 2, (y1 - y0) / 2))]

    zones = []
    for n, z in layout.get('zones', {}).items():
        poly = corners(z)
        xs, ys = [p[0] for p in poly], [p[1] for p in poly]
        zones.append({'name': n, 'rect': [min(xs), min(ys), max(xs), max(ys)], 'poly': poly,     # rect = bounding box
                      'color': '#%02x%02x%02x' % tuple(int(c * 255) for c in z['color'])})
    pose_file = yaml.safe_load((share / 'config' / 'poses.yaml').read_text())
    poses = pose_file['poses']

    params = yaml.safe_load((share / 'params' / 'cafe_nav2_params.yaml').read_text())
    fp = params['local_costmap']['local_costmap']['ros__parameters'].get('footprint')
    footprint = yaml.safe_load(fp) if isinstance(fp, str) else fp

    return {
        'png': png.tobytes() if ok else b'',
        'grid': image,                                  # grey map (0 = occupied): static obstacles for service.person_tick
        'info': {
            'resolution': float(meta['resolution']),
            'origin': [float(v) for v in meta['origin'][:2]],
            'width': int(image.shape[1]), 'height': int(image.shape[0]),
            'field': [v / 1000 for v in layout['field']['size']],
            'tables': tables, 'zones': zones,
            'poses': {n: {'x': p['x'], 'y': p['y'], 'yaw': p['yaw']} for n, p in poses.items()},
            'furniture': pose_file.get('furniture', []),   # exact table / chair outlines (generate)
            'yield': pose_file.get('yield', {}),        # give-way pockets (traffic)
            'lanes': pose_file.get('lanes', {}),        # one-robot sections (traffic)
            'serves': pose_file.get('serves', {}),      # serving stop -> table (a table may have two)
            'exits': pose_file.get('exits', {}),        # U-turn exits per serving stop (inner / outer lane)
            'oneway': pose_file.get('oneway'),          # one-way loop (path, stops, length) or None
            'ring': pose_file.get('ring'),
            'free': pose_file.get('free'),              # free driving: own pickup per robot, Nav2 paths              # two-way loop (trips cw / ccw, bay, waiting spots) or None
            'footprint': footprint,
            'source': os.fspath(share / 'maps' / 'cafe.yaml'),
        },
    }
