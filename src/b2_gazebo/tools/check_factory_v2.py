#!/usr/bin/env python3
"""Offline map and route regression. Run from source with numpy, scipy and PyYAML."""
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage
import yaml

import gen_factory_v2 as scene
import gen_map_from_world as grid

ROOT = Path(__file__).resolve().parents[1]
WORLD = ROOT / 'worlds/factory_v2.world'
MAP = ROOT / 'maps/factory_v2.yaml'
POINTS = ROOT.parent / 'b2_patrol/config/waypoints.yaml'


def main():
    tree = ET.parse(WORLD)
    assert ET.tostring(tree.getroot()) == formatted_source(), 'Regenerate the world'
    models = tree.findall('.//model')
    assert len({m.get('name') for m in models}) == len(models)
    config = yaml.safe_load(MAP.read_text(encoding='utf-8'))
    res = config['resolution']
    x0, y0, _ = config['origin']
    assert (x0, y0, res) == (-31.5, -23.5, .05)
    g = grid.Grid(x0, -x0, y0, -y0, res)
    g.fill_rect(-30, 30, -22, 22, grid.FREE)
    for kind, pose, size in grid.collect_obstacles(WORLD):
        if kind == 'box':
            g.fill_box(*pose, *size)
        else:
            g.fill_circle(*pose[:2], *size)
    pgm = (MAP.parent / config['image']).read_bytes().split(b'255\n', 1)[1]
    assert pgm == bytes(g.data), 'Map does not match fixed structures'

    def pixel(x, y):
        return g.h-1-math.floor((y-y0)/res), math.floor((x-x0)/res)

    def distance():
        free = np.frombuffer(g.data, dtype=np.uint8).reshape(g.h, g.w) == grid.FREE
        return ndimage.distance_transform_edt(free) * res

    def check_points(label):
        clearance = distance()
        # Conservative: allow full rotation, plus raster and discretization margin.
        regions, _ = ndimage.label(clearance > math.hypot(.56, .28) + .10)
        start = regions[pixel(0, 0)]
        assert start != 0
        goals = yaml.safe_load(POINTS.read_text(encoding='utf-8'))['waypoints']
        targets = [(p['x'], p['y']) for p in goals] + [(22, -12)]
        for pt in targets:
            assert regions[pixel(*pt)] == start, f'{label}: unreachable {pt}'
        print(label, 'A/B/C/D and hall reachable, centre clearances (m):',
              [round(float(clearance[pixel(*pt)]), 2) for pt in targets])

    check_points('fixed')
    traffic = []
    for model in models:
        name = model.get('name')
        if not name.startswith('dyn_'):
            continue
        x, y, z, _, _, yaw = map(float, model.findtext('pose').split())
        col = model.find('link/collision')
        assert col is not None
        cx, cy, cz, _, _, _ = map(float, col.findtext('pose').split())
        assert cx == cy == 0
        box = col.findtext('geometry/box/size')
        if box:
            w, d, h = map(float, box.split())
        else:
            h = float(col.findtext('geometry/cylinder/length'))
            w = d = 2 * float(col.findtext('geometry/cylinder/radius'))
        assert abs(.704 - (cz+z)) < h/2, f'{name} misses 2D scan'
        assert pgm[np.ravel_multi_index(pixel(x, y), (g.h, g.w))] == grid.FREE
        plugin = model.find('plugin')
        if plugin is None:
            g.fill_box(x, y, yaw, w, d)
        else:
            length = float(plugin.findtext('length'))
            assert float(plugin.findtext('speed')) > 0
            assert float(plugin.findtext('wait')) > 0
            traffic.append((name, x, y, yaw, length, math.hypot(w, d)/2))

    assert len(traffic) == 3
    check_points('with temporary obstacles')
    for name, x, y, yaw, length, radius in traffic:
        # Reserve each entire swept corridor before checking the next one.
        clearance = distance()
        for s in np.linspace(0, length, math.ceil(length/res)+1):
            row, col = pixel(x+math.cos(yaw)*s, y+math.sin(yaw)*s)
            assert clearance[row, col] > radius + .10, f'Blocked path: {name}'
        g.fill_box(x+.5*math.cos(yaw)*length, y+.5*math.sin(yaw)*length,
                   yaw, length+2*radius, 2*radius)
        print(name, 'swept corridor clear')


def formatted_source():
    root = scene.build()
    ET.indent(root)
    return ET.tostring(root)


if __name__ == '__main__':
    main()
