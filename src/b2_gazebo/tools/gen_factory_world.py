#!/usr/bin/env python3
"""生成"铜冶炼厂室外巡检"场景世界文件（factory.world）。

布局（俯视，+x 向东，+y 向北）：

      y=+22 ┌────────────────────────────────────────────────┐
            │  酸罐区(西北)            总降压变电站(东北)      │
            │  4 个立式储罐 + 围堰      2 台主变 + 控制楼       │
            │                                                │
            │        管廊(中北)                              │
            │  ══════════════════════════════ 东西主干道       │
            │  制氧站(东南)                              泵房  │
            │  2 个立式罐 + 厂房                              │
      y=-22 └────────────────────────────────────────────────┘
           x=-30                                            x=+30

用法：
  python3 gen_factory_world.py --out ../worlds/factory.world
"""

import argparse
import math

COL = {
    'asphalt': '0.22 0.22 0.24 1',
    'concrete': '0.62 0.62 0.60 1',
    'gravel': '0.45 0.42 0.38 1',
    'tank_white': '0.88 0.88 0.86 1',
    'tank_grey': '0.55 0.57 0.60 1',
    'steel': '0.45 0.48 0.52 1',
    'pipe': '0.70 0.72 0.74 1',
    'pipe_red': '0.65 0.15 0.12 1',
    'yellow': '0.90 0.75 0.10 1',
    'black': '0.08 0.08 0.08 1',
    'white': '0.92 0.92 0.92 1',
    'sign_green': '0.10 0.45 0.22 1',
    'sign_blue': '0.10 0.30 0.65 1',
    'sign_red': '0.65 0.10 0.10 1',
    'building': '0.78 0.78 0.74 1',
    'roof': '0.35 0.38 0.42 1',
    'fence': '0.35 0.38 0.40 1',
    'red_fire': '0.75 0.12 0.10 1',
}

parts = []
name_count = 0


def _name(prefix):
    global name_count
    name_count += 1
    return '%s_%03d' % (prefix, name_count)


def box(name, x, y, z, sx, sy, sz, color, yaw=0.0, collide=True, model_pose=None):
    """一个长方体模型。z 是中心高度。"""
    col = ('<collision name="collision"><geometry><box><size>%.3f %.3f %.3f</size></box>'
           '</geometry></collision>' % (sx, sy, sz)) if collide else ''
    parts.append((
        '<model name="%s"><static>true</static>'
        '<pose>%.3f %.3f %.3f 0 0 %.3f</pose>'
        '<link name="link">%s'
        '<visual name="visual"><geometry><box><size>%.3f %.3f %.3f</size></box></geometry>'
        '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>'
        '</link></model>'
    ) % (name, x, y, z, yaw, col, sx, sy, sz, color, color))


def cyl(name, x, y, z, r, h, color, collide=True, yaw=0.0):
    col = ('<collision name="collision"><geometry><cylinder><radius>%.3f</radius>'
           '<length>%.3f</length></cylinder></geometry></collision>' % (r, h)) if collide else ''
    parts.append((
        '<model name="%s"><static>true</static>'
        '<pose>%.3f %.3f %.3f 0 0 %.3f</pose>'
        '<link name="link">%s'
        '<visual name="visual"><geometry><cylinder><radius>%.3f</radius>'
        '<length>%.3f</length></cylinder></geometry>'
        '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>'
        '</link></model>'
    ) % (name, x, y, z, yaw, col, r, h, color, color))


def pipe_x(name, x0, x1, y, z, r, color):
    """沿 x 方向的水平管（圆柱体绕 y 转 90°）。"""
    length = abs(x1 - x0)
    cx = 0.5 * (x0 + x1)
    parts.append((
        '<model name="%s"><static>true</static>'
        '<pose>%.3f %.3f %.3f 0 1.5708 0</pose>' % (name, cx, y, z) +
        '<link name="link"><visual name="visual"><geometry><cylinder>'
        '<radius>%.3f</radius><length>%.3f</length></cylinder></geometry>'
        '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>'
        '</link></model>'
    ) % (r, length, color, color))


def pipe_y(name, x, y0, y1, z, r, color):
    length = abs(y1 - y0)
    cy = 0.5 * (y0 + y1)
    parts.append((
        '<model name="%s"><static>true</static>'
        '<pose>%.3f %.3f %.3f 1.5708 0 0</pose>' % (name, x, cy, z) +
        '<link name="link"><visual name="visual"><geometry><cylinder>'
        '<radius>%.3f</radius><length>%.3f</length></cylinder></geometry>'
        '<material><ambient>%s</ambient><diffuse>%s</diffuse></material></visual>'
        '</link></model>'
    ) % (r, length, color, color))


def sign(name, x, y, w, h, color, yaw=0.0, text_color='0.95 0.95 0.95 1'):
    """一块立在地上的标识牌：两根柱子 + 牌面 + 顶部色条。"""
    cyl(name + '_post1', x - w * 0.35 * math.cos(yaw), y, 1.0, 0.04, 2.0, COL['steel'])
    cyl(name + '_post2', x + w * 0.35 * math.cos(yaw), y, 1.0, 0.04, 2.0, COL['steel'])
    box(name + '_board', x, y, 2.1, w, 0.08, h, color, yaw=yaw, collide=False)
    box(name + '_stripe', x, y, 2.1 + h * 0.5 - 0.12, w, 0.10, 0.16, text_color,
        yaw=yaw, collide=False)


def road_line_x(x0, x1, y, dash=2.0, gap=2.0):
    x = x0
    while x < x1:
        box(_name('lane'), x + dash * 0.5, y, 0.012, dash, 0.12, 0.004, COL['white'], collide=False)
        x += dash + gap


def road_line_y(y0, y1, x, dash=2.0, gap=2.0):
    y = y0
    while y < y1:
        box(_name('lane'), x, y + dash * 0.5, 0.012, 0.12, dash, 0.004, COL['white'], collide=False)
        y += dash + gap


def build():
    # ---------------- 地形与道路 ----------------
    pipe_x('road_ew', -29, 29, 0.0, 0.006, 0.0001, COL['asphalt'])  # placeholder removed below
    parts.pop()  # remove placeholder; roads are boxes
    box('road_ew', 0, 0, 0.005, 58, 6, 0.01, COL['asphalt'], collide=False)
    box('road_ns', 0, 0, 0.005, 5, 42, 0.01, COL['asphalt'], collide=False)

    # 场地硬化（混凝土）
    box('yard', 0, 0, 0.002, 59, 43, 0.004, COL['concrete'], collide=False)

    # 道路标线
    road_line_x(-28, 28, 0.0)
    road_line_y(-20, 20, 0.0)

    # ---------------- 围墙与大门 ----------------
    box('fence_n', 0, 21.85, 1.1, 60, 0.3, 2.2, COL['fence'])
    box('fence_s', 0, -21.85, 1.1, 60, 0.3, 2.2, COL['fence'])
    box('fence_e', 29.85, 0, 1.1, 0.3, 44, 2.2, COL['fence'])
    # 西侧留大门（y∈[-2.5,2.5]）
    box('fence_w1', -29.85, 12.25, 1.1, 0.3, 19.5, 2.2, COL['fence'])
    box('fence_w2', -29.85, -12.25, 1.1, 0.3, 19.5, 2.2, COL['fence'])
    box('gate_post1', -29.5, 2.5, 1.3, 0.5, 0.5, 2.6, COL['steel'])
    box('gate_post2', -29.5, -2.5, 1.3, 0.5, 0.5, 2.6, COL['steel'])
    box('gate_arm', -29.5, 0.0, 1.1, 0.15, 4.8, 0.15, COL['yellow'], collide=False)

    # 门卫室
    box('guard_house', -27.0, 5.5, 1.5, 3.0, 2.5, 3.0, COL['building'])
    box('guard_roof', -27.0, 5.5, 3.1, 3.3, 2.8, 0.2, COL['roof'])

    # ---------------- 酸罐区（西北） ----------------
    # 围堰
    box('bund_n', -18, 18.65, 0.35, 19, 0.25, 0.7, COL['concrete'])
    box('bund_s1', -23.9, 5.35, 0.35, 7.2, 0.25, 0.7, COL['concrete'])
    box('bund_s2', -13.0, 5.35, 0.35, 6.2, 0.25, 0.7, COL['concrete'])
    box('bund_e', -8.6, 12.0, 0.35, 0.25, 13.5, 0.7, COL['concrete'])
    box('bund_w', -27.4, 12.0, 0.35, 0.25, 13.5, 0.7, COL['concrete'])
    # 四台立式储罐
    tanks = [(-24.5, 10.0), (-15.5, 10.0), (-24.5, 15.5), (-15.5, 15.5)]
    for i, (tx, ty) in enumerate(tanks):
        cyl('acid_tank_%d' % i, tx, ty, 3.5, 2.5, 7.0, COL['tank_white'])
        cyl('acid_tank_top_%d' % i, tx, ty, 7.15, 0.9, 0.35, COL['steel'])
        # 侧梯
        box('acid_ladder_%d' % i, tx - 2.55, ty, 1.8, 0.08, 0.5, 3.6, COL['steel'], collide=False)
    # 罐区泵组
    for i, (px, py) in enumerate([(-25.5, 4.6), (-23.0, 4.6)]):
        box('acid_pump_%d' % i, px, py, 0.45, 0.9, 0.7, 0.9, COL['steel'])
    # 进出管
    pipe_x('acid_pipe_main', -27.0, -9.0, 4.6, 1.0, 0.14, COL['pipe'])
    pipe_x('acid_pipe_2', -27.0, -9.0, 4.4, 1.25, 0.10, COL['pipe_red'])
    for i, (tx, ty) in enumerate(tanks):
        pipe_y('acid_drop_%d' % i, tx, 4.6, ty, 1.0, 0.10, COL['pipe'])
    sign('sign_acid', -13.0, 4.9, 5.0, 1.2, COL['sign_green'], yaw=0.0)

    # ---------------- 总降压变电站（东北） ----------------
    box('sub_pad', 18, 12.0, 0.01, 19, 12.0, 0.02, COL['gravel'], collide=False)
    # 两台主变压器
    for i, tx in enumerate([13.5, 20.5]):
        box('transformer_%d' % i, tx, 9.8, 1.6, 3.4, 2.4, 3.2, COL['tank_grey'])
        # 散热片
        for j, sy in enumerate([1.35, -1.35]):
            box('trans_fin_%d_%d' % (i, j), tx, 9.8 + sy, 1.6, 2.6, 0.12, 2.0, COL['steel'])
        # 套管
        for j, dx in enumerate([-0.9, 0.0, 0.9]):
            cyl('trans_bush_%d_%d' % (i, j), tx + dx, 9.8, 3.7, 0.14, 1.0, COL['pipe'])
    # 控制楼
    box('sub_building', 24.5, 15.5, 2.0, 6.0, 4.5, 4.0, COL['building'])
    box('sub_roof', 24.5, 15.5, 4.1, 6.4, 4.9, 0.2, COL['roof'])
    # 围栏
    for x in range(10, 28, 3):
        box(_name('sub_post_n'), x, 18.0, 0.7, 0.12, 0.12, 1.4, COL['fence'], collide=False)
        box(_name('sub_post_s'), x, 6.0, 0.7, 0.12, 0.12, 1.4, COL['fence'], collide=False)
    box('sub_rail_n', 18, 18.0, 1.2, 18, 0.06, 0.06, COL['fence'], collide=False)
    box('sub_rail_s1', 12.5, 6.0, 1.2, 7.0, 0.06, 0.06, COL['fence'], collide=False)
    box('sub_rail_s2', 23.5, 6.0, 1.2, 7.0, 0.06, 0.06, COL['fence'], collide=False)
    sign('sign_sub', 11.5, 5.2, 5.0, 1.2, COL['sign_blue'], yaw=0.0)

    # ---------------- 制氧站（东南） ----------------
    box('oxy_pad', 17.5, -11.5, 0.01, 19, 11.0, 0.02, COL['gravel'], collide=False)
    box('oxy_building', 21.0, -12.0, 2.2, 8.0, 6.0, 4.4, COL['building'])
    box('oxy_roof', 21.0, -12.0, 4.5, 8.4, 6.4, 0.2, COL['roof'])
    box('oxy_door', 16.9, -13.0, 1.2, 0.12, 1.6, 2.4, COL['sign_blue'], collide=False)
    for i, ty in enumerate([-9.2, -14.8]):
        cyl('oxy_tank_%d' % i, 11.5, ty, 2.75, 1.8, 5.5, COL['tank_white'])
        cyl('oxy_tank_top_%d' % i, 11.5, ty, 5.6, 0.55, 0.25, COL['steel'])
    pipe_x('oxy_pipe', 11.5, 17.0, -9.2, 1.2, 0.12, COL['pipe'])
    pipe_x('oxy_pipe2', 11.5, 17.0, -14.8, 1.2, 0.12, COL['pipe'])
    sign('sign_oxy', 17.0, -5.4, 5.0, 1.2, COL['sign_red'], yaw=0.0)

    # ---------------- 管廊（中北，沿 y=4.2） ----------------
    for x in [-10, -6, -4, 4, 6, 10]:
        box(_name('rack_col'), x, 4.2, 1.7, 0.3, 0.3, 3.4, COL['steel'])
    box('rack_beam', 0, 4.2, 3.35, 22.0, 1.0, 0.12, COL['steel'], collide=False)
    pipe_x('rack_pipe1', -10, 10, 4.0, 3.55, 0.12, COL['pipe'])
    pipe_x('rack_pipe2', -10, 10, 4.25, 3.55, 0.12, COL['pipe_red'])
    pipe_x('rack_pipe3', -10, 10, 4.5, 3.55, 0.10, COL['pipe'])

    # ---------------- 泵房（南侧） ----------------
    box('pump_house', -13.0, -10.0, 1.6, 6.0, 4.5, 3.2, COL['building'])
    box('pump_roof', -13.0, -10.0, 3.3, 6.4, 4.9, 0.2, COL['roof'])
    for i, px in enumerate([-10.5, -8.5]):
        box('pump_%d' % i, px, -6.6, 0.5, 0.9, 0.8, 1.0, COL['steel'])
    pipe_x('pump_pipe', -13.0, 6.0, -6.6, 0.9, 0.12, COL['pipe'])
    sign('sign_pump', -6.0, -5.0, 4.6, 1.1, COL['sign_blue'], yaw=0.0)

    # ---------------- 照明灯柱 ----------------
    for (lx, ly) in [(-12, 5.2), (14.5, 5.3), (-9.0, -5.1), (23.0, -5.3),
                     (-26, 6.0), (26, 6.0), (4.2, 19.0), (-6.5, -19.0)]:
        cyl(_name('lamp_post'), lx, ly, 3.0, 0.10, 6.0, COL['steel'])
        box(_name('lamp_head'), lx, ly, 6.05, 0.5, 0.9, 0.15, COL['white'], collide=False)

    # ---------------- 消火栓 / 警示桩 ----------------
    for (hx, hy) in [(-7.5, 5.3), (9.0, 5.4), (-6.0, -5.2), (13.0, -5.3)]:
        cyl(_name('hydrant'), hx, hy, 0.4, 0.13, 0.8, COL['red_fire'])
    for (bx, by) in [(-3.8, 5.0), (4.6, 5.1), (-5.4, -5.0), (3.8, -5.2)]:
        box(_name('bollard'), bx, by, 0.45, 0.20, 0.20, 0.9, COL['yellow'])

    # ---------------- 地标：烟囱 / 水塔 ----------------
    box('chimney_base', 26.5, -19.0, 1.0, 3.0, 3.0, 2.0, COL['concrete'])
    cyl('chimney', 26.5, -19.0, 10.0, 0.8, 16.0, COL['tank_grey'])
    cyl('chimney_band1', 26.5, -19.0, 6.0, 0.86, 1.2, COL['pipe_red'], collide=False)
    cyl('chimney_band2', 26.5, -19.0, 10.0, 0.86, 1.2, COL['white'], collide=False)
    cyl('chimney_band3', 26.5, -19.0, 14.0, 0.86, 1.2, COL['pipe_red'], collide=False)
    cyl('watertower_leg', -26.0, 20.0, 4.0, 0.35, 8.0, COL['steel'])
    cyl('watertower_tank', -26.0, 20.0, 8.6, 1.6, 2.2, COL['tank_white'])

    # ---------------- 巡检点地面标记（不碰撞） ----------------
    stations = [
        ('A', -18.0, 3.2, COL['sign_green']),
        ('B', 18.0, 3.2, COL['sign_blue']),
        ('C', 17.0, -3.2, COL['sign_red']),
        ('D', -10.0, -2.0, COL['yellow']),
    ]
    for nm, sx, sy, col in stations:
        box('station_%s' % nm, sx, sy, 0.015, 1.6, 1.6, 0.02, col, collide=False)

    return '\n'.join(parts)


HEAD = '''<?xml version="1.0"?>
<!-- ============================================================
     铜冶炼厂室外巡检场景（factory.world）

     布局（俯视，+x 向东，+y 向北）：
        · 西北：酸罐区（4 台立式储罐 r=3m h=7m + 围堰 + 泵 + 管线）
        · 东北：总降压变电站（2 台主变 + 控制楼 + 围栏）
        · 东南：制氧站（2 台立式罐 + 厂房）
        · 中北：管廊（立柱 + 3 根架空管道）
        · 南侧：泵房
        · 东西/南北主干道、围墙、大门、门卫室、照明灯柱、消火栓
     巡检点：A 酸罐区、B 变电站、C 制氧站、D 泵房/管廊
     ============================================================ -->
<sdf version="1.6">
  <world name="factory">

    <physics type="ode">
      <max_step_size>0.002</max_step_size>
      <real_time_update_rate>500</real_time_update_rate>
      <ode>
        <solver>
          <type>quick</type>
          <iters>50</iters>
          <sor>1.3</sor>
        </solver>
      </ode>
    </physics>

    <scene>
      <ambient>0.60 0.62 0.58 1</ambient>
      <background>0.72 0.78 0.86 1</background>
      <shadows>false</shadows>
    </scene>

    <light type="directional" name="sun">
      <cast_shadows>false</cast_shadows>
      <pose>0 0 20 0 0 0</pose>
      <diffuse>1.0 1.0 0.98 1</diffuse>
      <specular>0.25 0.25 0.25 1</specular>
      <direction>-0.35 0.25 -0.9</direction>
    </light>

    <gui fullscreen="0">
      <camera name="user_camera">
        <pose>-8 -12 14 0 0.5 0.9</pose>
      </camera>
    </gui>

    <!-- ============ 地面 ============ -->
    <model name="ground_plane">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>120 120</size></plane></geometry>
          <material>
            <ambient>0.25 0.26 0.23 1</ambient>
            <diffuse>0.34 0.36 0.30 1</diffuse>
          </material>
        </visual>
      </link>
    </model>

    <!-- ============ 场景设施 ============ -->
'''

TAIL = '''
  </world>
</sdf>
'''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='../worlds/factory.world')
    args = ap.parse_args()
    body = build()
    with open(args.out, 'w', encoding='utf-8') as f:
        f.write(HEAD)
        f.write(body)
        f.write(TAIL)
    print('wrote %s (%d models)' % (args.out, len(parts)))


if __name__ == '__main__':
    main()
