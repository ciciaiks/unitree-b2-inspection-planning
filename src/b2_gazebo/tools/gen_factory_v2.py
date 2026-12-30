#!/usr/bin/env python3
"""Offline generator for the B2 industrial yard. Coordinates in metres, +X east."""
import argparse
from math import atan2, cos, hypot, pi, sin
from pathlib import Path
import xml.etree.ElementTree as ET

import gen_factory_world as base
import gen_map_from_world as grid

# Painted steel, galvanised steel, cast concrete and traffic paint.
INK, BEAM, STEEL, ALU = '20303b', '405568', '8396a0', 'bfccd0'
WHITE, WALL, GLASS, ROOF = 'f4f6ed', 'cbd1cc', '24465b', '426c81'
ROAD, PAVE, STRIPE = '414950', 'a7afac', 'ffc02f'
RED, ORANGE, TEAL, BLUE, GREEN = 'cf4030', 'fa7718', '12877f', '2873ae', '398668'
HALF = pi / 2


def vec(*values):
    return ' '.join(f'{v:.5g}' for v in values)


def tag(parent, key, value):
    ET.SubElement(parent, key).text = str(value)


class Asset:
    """All trim belongs to the equipment link. Only physical envelopes use collision."""
    def __init__(self, world, name, x=0, y=0, yaw=0, moving=False):
        self.node = ET.SubElement(world, 'model', name=name)
        tag(self.node, 'static', 'false' if moving else 'true')
        tag(self.node, 'pose', vec(x, y, 0, 0, 0, yaw))
        self.link = ET.SubElement(self.node, 'link', name='body')
        if moving:
            tag(self.link, 'kinematic', 'true')
            tag(self.link, 'gravity', 'false')
        self.count = 0

    def shape(self, kind, xyz, size, color, solid, rpy):
        self.count += 1
        for role in (['collision'] if solid else []) + (['visual'] if color else []):
            obj = ET.SubElement(self.link, role, name=role + str(self.count))
            tag(obj, 'pose', vec(*xyz, *rpy))
            geo = ET.SubElement(ET.SubElement(obj, 'geometry'), kind)
            if kind == 'box':
                tag(geo, 'size', vec(*size))
            else:
                tag(geo, 'radius', size[0])
                if kind == 'cylinder':
                    tag(geo, 'length', size[1])
            if role == 'visual':
                rgb = [int(color[i:i+2], 16) / 255 for i in (0, 2, 4)]
                mat = ET.SubElement(obj, 'material')
                tag(mat, 'ambient', vec(*rgb, 1))
                tag(mat, 'diffuse', vec(*rgb, 1))
                tag(mat, 'specular', '0.12 0.13 0.14 1')

    def box(self, x, y, z, w, d, h, color, solid=False, yaw=0, pitch=0, roll=0):
        self.shape('box', (x, y, z), (w, d, h), color, solid, (roll, pitch, yaw))

    def cyl(self, x, y, z, r, h, color, solid=False, pitch=0, roll=0):
        self.shape('cylinder', (x, y, z), (r, h), color, solid, (roll, pitch, 0))

    def ball(self, x, y, z, r, color):
        self.shape('sphere', (x, y, z), (r,), color, False, (0, 0, 0))

    def beam(self, start, end, width, color, pipe=False):
        x, y, z = start
        dx, dy, dz = [a-b for a, b in zip(end, start)]
        length = hypot(hypot(dx, dy), dz)
        mid = (x+dx/2, y+dy/2, z+dz/2)
        pitch = atan2(-dz, hypot(dx, dy))
        self.shape('cylinder' if pipe else 'box', mid,
                   (width/2, length) if pipe else (length, width, width),
                   color, False, (0, pitch + (HALF if pipe else 0), atan2(dy, dx)))


def roads(world):
    m = Asset(world, 'yard_and_lane_markings')
    m.box(0, 0, .002, 60, 44, .004, PAVE)
    m.box(0, 0, .006, 59.6, 7.4, .004, ROAD)
    m.box(0, 0, .009, 7, 43.5, .004, ROAD)
    for side in (-1, 1):
        for y in (-3.48, 3.48):
            m.box(side*16.5, y, .015, 25.6, .09, .006, WHITE)
        for x in (-3.29, 3.29):
            m.box(x, side*12.65, .015, .09, 17.6, .006, WHITE)
        for t in range(5, 29, 3):
            m.box(side*t, 0, .016, 1.48, .10, .005, STRIPE)
            if t < 21:
                m.box(0, side*t, .016, .10, 1.48, .005, STRIPE)
        for x in (-23, -10, 10, 23):
            y = 1.68*side
            m.box(x, y, .017, 1.5, .12, .006, WHITE)
            for s in (-1, 1):
                m.box(x-.50*side, y+s*.20, .017, .61, .12, .006, WHITE,
                      yaw=s*side*.72)
    for i in range(-5, 6):
        m.box(-7, i*.6, .018, 2.1, .32, .008, WHITE)
    for i in range(-6, 7):
        m.box(17+i*.56, -1.65, .018, .28, 1.65, .008, WHITE)
    for y in (-6, -8, -10):
        for x in (4.1, 6.9):
            m.box(x, y, .015, .09, 1.4, .006, STRIPE)
    for x, y, angle, c in [(-19, 8.6, .33, TEAL), (18, 8.8, HALF, BLUE),
                            (15.5, -12, 0, ORANGE), (-12.5, -5.6, -.6, GREEN)]:
        p = Asset(world, 'inspection_pad_' + c, x, y, angle)
        p.box(0, 0, .025, 1.62, 1.42, .012, c)
        for s in (-1, 1):
            p.box(0, .63*s, .034, 1.46, .05, .006, WHITE)
            p.box(.71*s, 0, .034, .05, 1.25, .006, WHITE)
            p.box(.20, .14*s, .035, .48, .08, .006, WHITE, yaw=-s*.68)
        p.box(-.08, 0, .035, .88, .08, .006, WHITE)


def perimeter(world):
    m = Asset(world, 'boundary_and_security')
    for s in (-1, 1):
        m.box(0, 21.85*s, 1.05, 60, .30, 2.1, STEEL, True)
        m.box(0, 21.85*s, 2.12, 60, .36, .12, BEAM)
        for x in range(-28, 30, 4):
            m.box(x, 21.85*s, 1.1, .30, .45, 2.2, WALL)
        m.box(-29.85, 12.5*s, 1.05, .3, 19, 2.1, STEEL, True)
        m.box(-29.55, 3*s, 1.6, .6, .6, 3.2, BEAM, True)
        m.box(-29.55, 3*s, 2.7, .62, .62, .42, STRIPE)
    m.box(29.85, 0, 1.05, .3, 44, 2.1, STEEL, True)
    m.box(-29.55, 0, 3.48, .68, 6.6, .65, BLUE, True)
    # Retractable striped gate, represented at scanner height.
    m.box(-29.55, 0, .55, .16, 5.6, 1.1, BEAM, True)
    for j in range(-4, 5):
        m.box(-29.55, j*.6, 1, .2, .32, .21, STRIPE)
    for x, y in [(-23, -4.3), (-10.1, 4.4), (9, 4.4), (24, -4.6),
                 (-4.4, -15), (4.6, 17), (26, 5.6), (-25, 19.9)]:
        m.cyl(x, y, 2.9, .096, 5.8, BEAM, True)
        m.cyl(x, y, .48, .17, .96, STEEL, True)
        m.box(x, y-.45, 5.84, .09, 1.0, .1, BEAM)
        m.box(x, y-1, 5.8, .46, .72, .15, WHITE)
    for x, y in [(-9, -4.4), (10, -4.8), (-21.5, 4.5), (21, 4.5)]:
        m.cyl(x, y, .48, .16, .96, RED, True)
        m.ball(x, y, .96, .16, RED)
        m.cyl(x, y, .68, .095, .58, RED, pitch=HALF)
        m.cyl(x, y, .8, .17, .08, WHITE)


def hall(world, name, x, y, w, d, h, accent, door=False):
    m = Asset(world, name, x, y)
    # Open west-facing entrance with a genuine void and a 3 m aisle.
    if door:
        for s in (-1, 1):
            m.box(0, s*(d/2-.1), h/2, w, .2, h, WALL, True)
            m.box(-w/2+.1, s*(d+3)/4, h/2, .2, (d-3)/2, h, WALL, True)
            m.box(-w/2-.04, 1.55*s, 1.55, .14, .12, 3.1, STRIPE)
            m.box(1.7, s*2.1, .88, 3.8, .95, 1.76, BEAM, True)
            for j in range(4):
                m.cyl(.4+j*.84, s*2.1, 1.92, .29, .36, TEAL)
        m.box(-w/2+.1, 0, (h+3.1)/2, .2, 3, h-3.1, STEEL, True)
        m.box(w/2-.1, 0, h/2, .2, d, h, WALL, True)
        m.box(0, 0, .012, w, d, .012, '748383')
        for s in (-1, 1):
            m.box(0, s*1.24, .022, w, .08, .006, STRIPE)
    else:
        m.box(0, 0, h/2, w, d, h, WALL, True)
        m.box(-w/2-.03, 0, 1.24, .06, min(d*.6, 3), 2.48, STEEL)
        for k in range(1, 7):
            m.box(-w/2-.07, 0, .34*k, .03, min(d*.6, 3), .042, BEAM)
    for s in (-1, 1):
        m.box(0, s*(d/2+.02), h-.55, w, .08, .46, accent)
        m.box(0, s*(d/2+.03), .26, w, .1, .5, BEAM)
        n = max(2, int(w/1.55))
        for j in range(n):
            u = -w/2 + w*(j+.5)/n
            m.box(u, s*(d/2+.06), h-1.39, w/n-.27, .08, .84, GLASS)
            m.box(u, s*(d/2+.12), h-1.39, .05, .03, .84, ALU)
            m.box(u-w/(2*n), s*(d/2+.07), h/2, .12, .16, h, STEEL)
    m.box(0, 0, h+.12, w+.46, d+.5, .24, ROOF, True)
    for i in range(int(w)):
        m.box(-w/2+i+.48, 0, h+.28, .055, d+.39, .08, STEEL)
    for j in (-1, 1):
        m.box(j*w*.23, 0, h+.5, 1.2, 1.15, .55, ALU)
        m.cyl(j*w*.23, 0, h+.81, .43, .1, INK)
        for k in range(-2, 3):
            m.box(j*w*.23, k*.14, h+.88, .77, .03, .04, STEEL)


def vessel(world, name, x, y, r, h, band):
    m = Asset(world, name, x, y)
    m.cyl(0, 0, .21, r+.16, .42, STEEL, True)
    m.cyl(0, 0, h/2+.18, r, h-.36, WHITE, True)
    for k in range(1, 5):
        m.cyl(0, 0, h*k/5, r+.015, .046, ALU)
    m.cyl(0, 0, h-.68, r+.02, .65, band)
    m.cyl(0, 0, h, r+.08, .12, ALU)
    m.cyl(0, 0, h+.17, r*.22, .32, BEAM)
    m.cyl(0, 0, h+.35, r*.24, .09, STEEL)
    for i in range(10):
        a, b = i*pi/5, (i+1)*pi/5
        xx, yy = .94*r*cos(a), .94*r*sin(a)
        m.cyl(xx, yy, h+.48, .026, .95, STRIPE)
        m.beam((xx, yy, h+.94), (.94*r*cos(b), .94*r*sin(b), h+.94), .046, STRIPE)
    for s in (-1, 1):
        m.cyl(.25*s, -r-.08, h/2+.32, .032, h+.64, STRIPE)
    for k in range(1, int(h/.36)+2):
        m.box(0, -r-.08, .36*k, .54, .046, .046, BEAM)
    m.cyl(r+.06, 0, h*.47, .095, h*.94, band)
    for z in (.85, 1.12, h*.9):
        m.cyl(r+.06, 0, z, .16, .075, BEAM)


def process_areas(world):
    # A • containment with a clear southern inspection entrance.
    m = Asset(world, 'acid_bund')
    m.box(-18, 18.9, .48, 20.2, .26, .96, WALL, True)
    for x in (-28, -8):
        m.box(x, 12.2, .48, .24, 13.6, .96, WALL, True)
    for x, w in [(-24.5, 7), (-12.5, 9)]:
        m.box(x, 5.5, .48, w, .28, .96, WALL, True)
        m.box(x, 5.5, 1, w, .32, .09, STRIPE)
        for z, c in [(1.24, TEAL), (1.55, RED)]:
            m.cyl(x, 5.5, z, .125, w, c, pitch=HALF)
        for s in (-1, 1):
            m.cyl(x+s*(w/2-.4), 5.5, 1.15, .12, .54, BEAM)
    for i, (x, y) in enumerate([(-24.6, 9.3), (-14.4, 9.3),
                                (-24.6, 15.3), (-14.4, 15.3)]):
        vessel(world, 'acid_tank_'+str(i+1), x, y, 2.34, 6.4, TEAL)

    # B • fenced transformer bays with a central maintenance gallery.
    m = Asset(world, 'substation_fence')
    for x, y, length, angle in [(18, 18.9, 20, 0), (8, 12.45, 12.9, HALF),
                                 (28, 12.45, 12.9, HALF), (12, 6, 8, 0), (24, 6, 8, 0)]:
        m.box(x, y, .96, length, .11, 1.92, None, True, angle)
        for z in (.2, .76, 1.83):
            m.box(x, y, z, length, .10, .10, BEAM, yaw=angle)
        n = int(length/.42)
        for j in range(n+1):
            t = length*(j/n-.5)
            m.box(x+cos(angle)*t, y+sin(angle)*t, .96, .055, .055, 1.92, BEAM)
    for i, x in enumerate((13, 21.8)):
        t = Asset(world, 'power_transformer_'+str(i+1), x, 9.85)
        t.box(0, 0, .23, 4.6, 3.56, .46, STEEL, True)
        t.box(0, 0, 1.74, 3.62, 2.22, 2.7, '71888b', True)
        t.box(0, 0, 3.13, 3.9, 2.5, .18, BEAM)
        for s in (-1, 1):
            t.box(0, s*1.34, 1.65, 3.4, .46, 2.04, None, True)
            for j in range(-8, 9):
                t.box(j*.2, 1.34*s, 1.65, .084, .5, 2.04, ALU)
        t.cyl(0, .83, 3.61, .39, 3.2, STEEL, pitch=HALF)
        for j in range(-1, 2):
            t.cyl(j, -.55, 3.97, .095, 1.56, INK)
            for k in range(6):
                t.cyl(j, -.55, 3.46+k*.19, .19, .083, '854437')
            t.cyl(j, -.55, 4.81, .12, .19, STRIPE)
        t.box(1.87, 0, 1.6, .2, .8, 1.16, WHITE)
        t.box(1.98, 0, 1.83, .03, .5, .31, INK)
    hall(world, 'relay_house', 21.6, 15.62, 9.4, 4.4, 3.8, BLUE)

    # C • oxygen plant with a walk-in compressor hall.
    hall(world, 'compressor_hall', 22, -12, 10, 7.6, 5, BLUE, door=True)
    for i, y in enumerate((-9.0, -15.1)):
        vessel(world, 'oxygen_vessel_'+str(i+1), 11.2, y, 1.73, 7.6, BLUE)
    for x in (9.2, 11.8, 14.4):
        m.cyl(x, -19, 3.1, .85, 6.2, ALU, True)
        m.cyl(x, -19, 5.7, .87, .34, BLUE)
        m.cyl(x, -19, 6.3, .28, .32, BEAM)
    for y in (-9, -15.1):
        m.cyl(15, y, 3, .13, 4, BLUE, pitch=HALF)
        m.cyl(15, y, 3.38, .10, 4, ALU, pitch=HALF)
    # D • pump motors, manifold and service warehouse.
    hall(world, 'pump_station', -13, -12.6, 7.6, 6.3, 4.1, GREEN)
    hall(world, 'maintenance_depot', -23, -13, 8.0, 11.4, 5.7, ORANGE)
    hall(world, 'gatehouse', -27, -5.33, 3.1, 2.48, 3.1, BLUE)
    for i, x in enumerate((-15.3, -12.5, -9.7)):
        p = Asset(world, 'water_pump_'+str(i+1), x, -7.88)
        p.box(0, 0, .17, 2.17, 1.12, .34, BEAM, True)
        p.box(0, 0, .78, 2, .93, 1.03, None, True)
        p.cyl(-.38, 0, .8, .42, 1.18, TEAL, pitch=HALF)
        for k in range(7):
            p.cyl(-.8+.14*k, 0, .8, .46, .047, ALU, pitch=HALF)
        p.cyl(.55, 0, .83, .48, .59, BLUE, pitch=HALF)
        p.cyl(.55, 0, 1.57, .149, 1.17, BLUE)
        p.cyl(.55, 0, 1.45, .23, .10, BEAM)
        p.cyl(.55, .0, 1.77, .21, .11, RED, roll=HALF)
    m.cyl(-11.95, -7.88, 2.15, .17, 6.0, BLUE, pitch=HALF)
    for x in (-15.4, -11.7, -8):
        m.cyl(x, -18.6, 2.8, 1.12, 5.6, STEEL, True)
        m.cyl(x, -18.6, 5.65, 1.18, .24, BEAM)
        m.cyl(x, -18.6, 5.8, .92, .12, INK)
    for x, y, height in [(-5.84, -17, 14), (26.7, -19, 17)]:
        m.cyl(x, y, height/2, .77, height, WALL, True)
        for k in (1, 3, 5):
            m.cyl(x, y, height-k, .79, 1, RED)
        m.cyl(x, y, height+.06, .64, .13, INK)


def gantry(world):
    m = Asset(world, 'process_pipe_bridge')
    for x in (-14, -9, -4, 4, 9, 14):
        for y in (4.05, 5.06):
            m.box(x, y, 2.06, .21, .21, 4.12, BEAM, True)
            m.box(x, y, .37, .39, .39, .74, STRIPE, True)
            m.box(x, y, .45, .40, .40, .19, INK)
        m.box(x, 4.55, 3.54, .25, 1.59, .2, BEAM)
    for y in (4.05, 5.06):
        for z in (3.56, 4.42):
            m.box(0, y, z, 28.3, .11, .13, STEEL)
        for k in range(20):
            m.beam((-14+1.4*k, y, 3.56+.86*(k%2)),
                   (-12.6+1.4*k, y, 4.42-.86*(k%2)), .078, BEAM)
    # One elevated collision envelope, ignored by the navigation map.
    m.box(0, 4.55, 4, 28.3, 1.36, 1.1, None, True)
    for y, c in [(4.26, TEAL), (4.55, ALU), (4.84, RED)]:
        m.cyl(0, y, 3.93, .133, 28, c, pitch=HALF)
        for x in (-14, 14):
            m.cyl(x, y, 2.58, .133, 2.7, c)
            m.cyl(x, y, 1.56, .20, .10, BEAM)
        for x in range(-12, 13, 4):
            m.cyl(x, y, 3.93, .162, .12, BEAM, pitch=HALF)


def signs(world):
    glyphs = {
        'A': [(0,0,.5,1), (.5,1,1,0), (.22,.4,.78,.4)],
        'B': [(0,0,0,1), (0,1,.8,1), (.8,1,1,.75), (1,.75,.8,.5),
              (0,.5,.8,.5), (.8,.5,1,.25), (1,.25,.8,0), (.8,0,0,0)],
        'C': [(0,0,0,1), (0,1,1,1), (0,0,1,0)],
        'D': [(0,0,0,1), (0,1,.66,1), (.66,1,1,.72), (1,.72,1,.28),
              (1,.28,.66,0), (.66,0,0,0)]}
    for letter, x, y, yaw, c in [('A',-22,5.26,0,TEAL), ('B',14.9,5.81,0,BLUE),
                                  ('C',16.8,-9.53,-HALF,ORANGE), ('D',-16,-7.14,pi,GREEN)]:
        m = Asset(world, 'area_id_'+letter, x, y, yaw)
        m.box(0, 0, 1.1, .13, .13, 2.2, BEAM, True)
        m.box(0, 0, 2.22, 1.35, .14, 1.35, c, True)
        m.box(0, -.08, 1.68, 1.35, .03, .12, STRIPE)
        for a, b, u, v in glyphs[letter]:
            m.beam((a*.57-.285, -.10, 1.92+b*.72),
                   (u*.57-.285, -.10, 1.92+v*.72), .09, WHITE)


def pallet(world, name, x, y, yaw):
    m = Asset(world, name, x, y, yaw)
    m.box(0, 0, .64, 1.32, 1.03, 1.28, None, True)
    for i in (-1, 0, 1):
        m.box(i*.53, 0, .085, .15, 1.03, .17, '95633d')
    m.box(0, 0, .20, 1.32, 1.03, .07, 'b88951')
    m.box(0, 0, .744, 1.24, .95, 1.02, 'd19b5d')
    for s in (-1, 1):
        m.box(s*.34, 0, .75, .06, .97, 1.05, INK)
        m.box(0, s*.48, .77, .32, .025, .23, WHITE)


def motion(m, length, speed, wait, reverse):
    plugin = ET.SubElement(m.node, 'plugin', name='shuttle', filename='libb2_shuttle.so')
    for k, v in [('length', length), ('speed', speed), ('wait', wait),
                 ('reverse', int(reverse))]:
        tag(plugin, k, v)


def worker(world, name, x, y, yaw, length):
    m = Asset(world, name, x, y, yaw, moving=True)
    m.cyl(0, 0, .91, .29, 1.78, None, True)
    m.box(0, 0, 1.18, .33, .43, .60, ORANGE)
    m.box(0, 0, .91, .32, .4, .17, INK)
    for z in (1.04, 1.18):
        m.box(0, 0, z, .34, .44, .054, 'e4edb0')
    for s in (-1, 1):
        m.box(0, s*.13, 1.33, .34, .053, .31, 'e4edb0')
    m.ball(.02, 0, 1.60, .155, 'c6946b')
    m.cyl(.035, 0, 1.69, .20, .042, STRIPE)
    m.ball(0, 0, 1.69, .161, STRIPE)
    m.box(.153, 0, 1.62, .04, .24, .057, GLASS)
    # Independent kinematic links with local origins at the hips and shoulders.
    for i in range(4):
        s = 1 if i % 2 else -1
        m.link = ET.SubElement(m.node, 'link', name='limb_'+str(i))
        tag(m.link, 'gravity', 'false')
        tag(m.link, 'kinematic', 'true')
        if i < 2:
            tag(m.link, 'pose', vec(0, s*.108, .91, 0, 0, 0))
            m.box(0, 0, -.39, .158, .158, .78, BEAM)
            m.box(.035, 0, -.81, .262, .174, .155, INK)
        else:
            tag(m.link, 'pose', vec(0, s*.244, 1.39, 0, 0, 0))
            m.box(0, 0, -.245, .112, .112, .49, BEAM)
            m.ball(0, 0, -.49, .066, 'c6946b')
    motion(m, length, .5, 1.5, False)


def forklift(world):
    m = Asset(world, 'dyn_forklift', 5.5, -11, HALF, moving=True)
    m.box(0, 0, 1.12, 2.74, 1.34, 2.22, None, True)
    m.box(-.36, 0, .64, 1.92, 1.21, .84, STRIPE)
    m.box(-.97, 0, .94, .65, 1.23, .79, ORANGE)
    m.box(-.38, 0, 1.44, .31, .66, .63, INK)
    m.box(-.28, 0, 2.15, 1.46, 1.26, .13, INK)
    m.cyl(-.82, 0, 2.28, .084, .16, ORANGE)
    for s in (-1, 1):
        m.box(.62, .45*s, 1.12, .13, .14, 2.22, BEAM)
        m.box(.98, .35*s, .24, .76, .13, .1, BEAM)
        m.box(1.01, .22*s, .72, .62, .43, .84, 'cc915a')
        for x in (-.92, .32):
            m.box(x, .55*s, 1.61, .086, .084, 1.1, INK)
            m.cyl(x, .53*s, .325, .316, .26, INK, roll=HALF)
            m.cyl(x, .667*s, .325, .146, .025, STEEL, roll=HALF)
    motion(m, 9, 1, 2, True)


def build():
    root = ET.fromstring(base.HEAD + base.TAIL)
    world = root.find('world')
    world.set('name', 'factory_v2')
    world.find('gui/camera/pose').text = '-31 -37 32 0 0.59 0.87'
    world.find('scene/ambient').text = '0.47 0.51 0.55 1'
    world.find('light/diffuse').text = '0.79 0.77 0.72 1'
    roads(world)
    perimeter(world)
    process_areas(world)
    gantry(world)
    signs(world)
    for i in range(3):
        pallet(world, 'stores_'+str(i), -21.6+i*1.58, -6.12, 0)
    # The existing grid exporter excludes dyn_* even for stationary surprises.
    pallet(world, 'dyn_pallet_west', -12, 3.15, .17)
    pallet(world, 'dyn_pallet_south', -2, -5.65, -.28)
    m = Asset(world, 'dyn_work_barrier', 16.75, 2.15, -.12)
    m.box(0, 0, .54, 1.86, .52, 1.08, None, True)
    m.box(0, 0, .20, 1.86, .52, .39, RED)
    m.box(0, 0, .70, 1.84, .29, .69, WHITE)
    for j in range(-2, 3):
        m.box(.34*j, 0, .70, .174, .3, .63, RED, pitch=.38)
    worker(world, 'dyn_worker_west', -7, -3.5, HALF, 8.8)
    worker(world, 'dyn_worker_east', 12.8, -1.65, 0, 8.4)
    forklift(world)
    return root


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[1],
                    help='b2_gazebo source or output directory')
    out = ap.parse_args().root
    path = out / 'worlds/factory_v2.world'
    path.parent.mkdir(parents=True, exist_ok=True)
    root = build()
    ET.indent(root)
    path.write_bytes(ET.tostring(root, encoding='utf-8', xml_declaration=True) + b'\n')
    print(path, len(root.findall('.//model')), 'models,',
          len(root.findall('.//collision')), 'collision geometries')
    grid.main(['--world', str(path), '--out-dir', str(out / 'maps'),
               '--name', 'factory_v2', '--resolution', '0.05'])


if __name__ == '__main__':
    main()
