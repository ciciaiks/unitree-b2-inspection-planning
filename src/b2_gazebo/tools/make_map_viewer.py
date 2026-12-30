#!/usr/bin/env python3
"""生成自包含的 2D/3D 地图查看器（单个 HTML，双击浏览器打开即可看）。

读取 FAST-LIO 保存的三个文件：
  factory_map_lio.pgm / factory_map_lio.yaml   （2D 占用栅格）
  factory_map_lio_3d.pcd                      （累计 3D 点云，二进制 x y z）

用法：
  python3 make_map_viewer.py \
      --pgm ../maps/factory_map_lio.pgm \
      --yaml ../maps/factory_map_lio.yaml \
      --pcd ../maps/factory_map_lio_3d.pcd \
      --out ../../../docs/lio_viewer/map_viewer.html
"""

import argparse
import base64
import json
import math
import os
import re


def read_pgm(path):
    with open(path, 'rb') as f:
        data = f.read()
    # 解析 P5 header（忽略 # 注释）
    tokens = []
    i = 0
    while len(tokens) < 4:
        while data[i:i + 1].isspace():
            i += 1
        if data[i:i + 1] == b'#':
            while data[i:i + 1] not in (b'\n', b''):
                i += 1
            continue
        j = i
        while not data[j:j + 1].isspace():
            j += 1
        tokens.append(data[i:j].decode('ascii'))
        i = j
    assert tokens[0] == 'P5', 'only P5 (binary) PGM supported'
    w, h = int(tokens[1]), int(tokens[2])
    i += 1  # 跳过 maxval 后的单个空白
    pixels = data[i:i + w * h]
    assert len(pixels) == w * h, 'pgm data size mismatch'
    return w, h, pixels


def read_yaml_basic(path):
    res, origin = 0.05, [0.0, 0.0]
    with open(path, 'r', encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            m = re.match(r'resolution:\s*([0-9.]+)', line)
            if m:
                res = float(m.group(1))
            m = re.match(r'origin:\s*\[([^\]]+)\]', line)
            if m:
                parts = [p.strip() for p in m.group(1).split(',')]
                origin = [float(parts[0]), float(parts[1])]
    return res, origin


def read_pcd(path):
    with open(path, 'rb') as f:
        data = f.read()
    idx = data.index(b'DATA binary\n') + len(b'DATA binary\n')
    header = data[:idx].decode('ascii', 'replace')
    fields = None
    sizes = None
    points = None
    for line in header.splitlines():
        if line.startswith('FIELDS'):
            fields = line.split()[1:]
        elif line.startswith('SIZE'):
            sizes = [int(x) for x in line.split()[1:]]
        elif line.startswith('POINTS'):
            points = int(line.split()[1])
    assert fields == ['x', 'y', 'z'], 'only FIELDS x y z supported: %r' % (fields,)
    step = sum(sizes)
    n = points if points else (len(data) - idx) // step
    import numpy as np
    arr = np.frombuffer(data[idx:idx + n * step], dtype='<f4')
    arr = arr.reshape(n, step // 4)
    xyz = arr[:, :3].astype('float32')
    return xyz


def hsl_to_rgb(h, s, l):
    # h in [0,1), s,l in [0,1]
    def hue(p, q, t):
        if t < 0:
            t += 1
        if t > 1:
            t -= 1
        if t < 1 / 6:
            return p + (q - p) * 6 * t
        if t < 1 / 2:
            return q
        if t < 2 / 3:
            return p + (q - p) * (2 / 3 - t) * 6
        return p
    if s == 0:
        r = g = b = l
    else:
        q = l * (1 + s) if l < 0.5 else l + s - l * s
        p = 2 * l - q
        r = hue(p, q, h + 1 / 3)
        g = hue(p, q, h)
        b = hue(p, q, h - 1 / 3)
    return [int(r * 255), int(g * 255), int(b * 255)]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--pgm', required=True)
    ap.add_argument('--yaml', required=True)
    ap.add_argument('--pcd', required=True)
    ap.add_argument('--out', required=True)
    ap.add_argument('--max-points', type=int, default=120000)
    args = ap.parse_args()

    w, h, pixels = read_pgm(args.pgm)
    res, origin = read_yaml_basic(args.yaml)
    xyz = read_pcd(args.pcd)

    total = int(xyz.shape[0])
    stride = max(1, int(math.ceil(total / args.max_points)))
    if stride > 1:
        xyz_show = xyz[::stride]
    else:
        xyz_show = xyz
    n = int(xyz_show.shape[0])
    zmin = float(xyz[:, 2].min())
    zmax = float(xyz[:, 2].max())
    cx = float((xyz[:, 0].min() + xyz[:, 0].max()) / 2)
    cy = float((xyz[:, 1].min() + xyz[:, 1].max()) / 2)

    map_json = {
        'w': w, 'h': h, 'res': res,
        'x0': origin[0], 'y0': origin[1],
        'b64': base64.b64encode(bytes(pixels)).decode('ascii'),
    }
    cloud_json = {
        'n': n, 'total': total, 'zmin': zmin, 'zmax': zmax,
        'cx': cx, 'cy': cy,
        'b64': base64.b64encode(xyz_show.astype('<f4').tobytes()).decode('ascii'),
    }

    html = HTML_TEMPLATE
    html = html.replace('__MAP_JSON__', json.dumps(map_json))
    html = html.replace('__CLOUD_JSON__', json.dumps(cloud_json))
    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, 'w', encoding='utf-8', newline='\n') as f:
        f.write(html)
    print('wrote %s (%d 2D px, %d/%d 3D pts)' % (args.out, w * h, n, total))


HTML_TEMPLATE = r'''<!doctype html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<title>B2 FAST-LIO 2D / 3D 地图</title>
<style>
  html,body{margin:0;height:100%;background:#0e1116;color:#d7dde5;
            font-family:system-ui,"Segoe UI","Microsoft YaHei",sans-serif;overflow:hidden}
  h1{font-size:15px;font-weight:600;margin:8px 14px 6px}
  .bar{display:flex;gap:10px;align-items:center;margin:0 14px 8px;flex-wrap:wrap;font-size:12px;color:#9fb0c3}
  .bar button{background:#1f6feb;border:0;color:#fff;padding:5px 10px;border-radius:5px;cursor:pointer;font-size:12px}
  .bar button.gray{background:#30363d}
  .wrap{display:grid;grid-template-columns:1fr 1fr;gap:12px;padding:0 14px 14px;
        box-sizing:border-box;height:calc(100% - 76px)}
  .panel{background:#161b22;border:1px solid #30363d;border-radius:8px;display:flex;
         flex-direction:column;min-width:0;min-height:0}
  .panel h2{font-size:12px;margin:7px 10px;color:#9fb0c3;font-weight:500}
  .panel .body{flex:1;min-height:0;position:relative}
  canvas{width:100%;height:100%;display:block}
  #c3d{cursor:grab}
  .hint{position:absolute;left:8px;bottom:5px;font-size:11px;color:#8b98a9;pointer-events:none}
  @media (max-width:820px){.wrap{grid-template-columns:1fr;grid-template-rows:1fr 1fr;height:calc(100% - 96px)}}
</style>
</head>
<body>
<h1>B2 FAST-LIO 2D / 3D 地图（离线查看器）</h1>
<div class="bar">
  <span id="info"></span>
  <label><input type="checkbox" id="hideGround"> 隐藏地面</label>
  <button id="btnReset" class="gray">重置视角</button>
  <button id="btnPng2d">保存 2D 截图</button>
  <button id="btnPng3d">保存 3D 截图</button>
</div>
<div class="wrap">
  <div class="panel">
    <h2>二维地图（占用栅格，<span id="res"></span> m/格）</h2>
    <div class="body"><canvas id="c2d"></canvas>
      <div class="hint">灰=未知 / 黑=占用 / 白=空闲</div></div>
  </div>
  <div class="panel">
    <h2>三维点云（累计 <span id="pcnt"></span> 点，按高度上色）</h2>
    <div class="body"><canvas id="c3d"></canvas>
      <div class="hint">拖动旋转 / 滚轮缩放</div></div>
  </div>
</div>
<script>
const MAP = __MAP_JSON__;
const CLOUD = __CLOUD_JSON__;

function b64bytes(b64) {
  const s = atob(b64);
  const out = new Uint8Array(s.length);
  for (let i = 0; i < s.length; i++) out[i] = s.charCodeAt(i);
  return out;
}

/* ---------------- 2D 栅格 ---------------- */
const mapBytes = b64bytes(MAP.b64);
const off2d = document.createElement('canvas');
off2d.width = MAP.w; off2d.height = MAP.h;
(function () {
  const g = off2d.getContext('2d');
  const img = g.createImageData(MAP.w, MAP.h);
  for (let i = 0; i < MAP.w * MAP.h; i++) {
    const v = mapBytes[i], o = i * 4;
    let r, g2, b;
    if (v === 205) { r = g2 = b = 120; }          // 未知
    else if (v === 254) { r = g2 = b = 245; }     // 空闲
    else if (v === 0) { r = g2 = b = 20; }        // 占用
    else { const t = v / 255; r = g2 = b = Math.round(40 + t * 180); }
    img.data[o] = r; img.data[o + 1] = g2; img.data[o + 2] = b; img.data[o + 3] = 255;
  }
  g.putImageData(img, 0, 0);
})();

const c2d = document.getElementById('c2d');
const g2d = c2d.getContext('2d');
function draw2d() {
  const W = c2d.parentElement.clientWidth, H = c2d.parentElement.clientHeight;
  if (W <= 0 || H <= 0) return;
  c2d.width = W; c2d.height = H;
  g2d.fillStyle = '#0b0f14'; g2d.fillRect(0, 0, W, H);
  const scale = Math.min(W / MAP.w, H / MAP.h);
  const dw = MAP.w * scale, dh = MAP.h * scale;
  const dx = (W - dw) / 2, dy = (H - dh) / 2;
  g2d.imageSmoothingEnabled = false;
  g2d.drawImage(off2d, dx, dy, dw, dh);
  // 10 m 比例尺
  const px10 = 10 / MAP.res * scale;
  g2d.strokeStyle = '#e6edf3'; g2d.lineWidth = 2;
  g2d.beginPath();
  g2d.moveTo(dx + 10, dy + dh - 14);
  g2d.lineTo(dx + 10 + px10, dy + dh - 14);
  g2d.stroke();
  g2d.fillStyle = '#e6edf3'; g2d.font = '11px sans-serif';
  g2d.fillText('10 m', dx + 10, dy + dh - 18);
}

/* ---------------- 3D 点云 ---------------- */
const cbytes = b64bytes(CLOUD.b64);
const P = new Float32Array(cbytes.buffer);
const N = CLOUD.n;
const cols = new Uint8Array(N * 3);
function hsl2rgb(h, s, l) {
  function hue(p, q, t) {
    if (t < 0) t += 1;
    if (t > 1) t -= 1;
    if (t < 1 / 6) return p + (q - p) * 6 * t;
    if (t < 1 / 2) return q;
    if (t < 2 / 3) return p + (q - p) * (2 / 3 - t) * 6;
    return p;
  }
  let r, g, b;
  if (s === 0) { r = g = b = l; }
  else {
    const q = l < 0.5 ? l * (1 + s) : l + s - l * s;
    const p = 2 * l - q;
    r = hue(p, q, h + 1 / 3); g = hue(p, q, h); b = hue(p, q, h - 1 / 3);
  }
  return [Math.round(r * 255), Math.round(g * 255), Math.round(b * 255)];
}
(function () {
  const span = Math.max(1e-6, CLOUD.zmax - CLOUD.zmin);
  for (let i = 0; i < N; i++) {
    const t = Math.max(0, Math.min(1, (P[i * 3 + 2] - CLOUD.zmin) / span));
    const c = hsl2rgb((1 - t) * 0.66, 1, 0.5);   // 低=蓝 高=红
    cols[i * 3] = c[0]; cols[i * 3 + 1] = c[1]; cols[i * 3 + 2] = c[2];
  }
})();

const c3d = document.getElementById('c3d');
const g3d = c3d.getContext('2d');
let yaw = -0.7, pitch = 0.75, zoom = 1.0;
let drag = null;
function draw3d() {
  const W = c3d.parentElement.clientWidth, H = c3d.parentElement.clientHeight;
  if (W <= 0 || H <= 0) return;
  c3d.width = W; c3d.height = H;
  const img = g3d.createImageData(W, H);
  const d = img.data;
  for (let i = 0; i < d.length; i += 4) { d[i] = 10; d[i + 1] = 13; d[i + 2] = 18; d[i + 3] = 255; }
  const cx = W * 0.5, cy = H * 0.55;
  const s = Math.min(W, H) / 75 * zoom;
  const cyaw = Math.cos(yaw), syaw = Math.sin(yaw);
  const cp = Math.cos(pitch), sp = Math.sin(pitch);
  const hide = document.getElementById('hideGround').checked;
  const zcut = CLOUD.zmin + 0.35;
  for (let i = 0; i < N; i++) {
    const o = i * 3;
    const z = P[o + 2];
    if (hide && z < zcut) continue;
    const x = P[o] - CLOUD.cx, y = P[o + 1] - CLOUD.cy;
    const x1 = x * cyaw - y * syaw;
    const y1 = x * syaw + y * cyaw;
    const sx = cx + x1 * s;
    const sy = cy - (z * cp - y1 * sp) * s;
    const px = sx | 0, py = sy | 0;
    if (px < 1 || py < 1 || px >= W - 1 || py >= H - 1) continue;
    const r = cols[o], g = cols[o + 1], b = cols[o + 2];
    for (let ddy = 0; ddy < 2; ddy++) {
      for (let ddx = 0; ddx < 2; ddx++) {
        const idx = ((py + ddy) * W + px + ddx) * 4;
        d[idx] = r; d[idx + 1] = g; d[idx + 2] = b; d[idx + 3] = 255;
      }
    }
  }
  g3d.putImageData(img, 0, 0);
}

c3d.addEventListener('mousedown', (e) => { drag = { x: e.clientX, y: e.clientY }; c3d.style.cursor = 'grabbing'; });
window.addEventListener('mousemove', (e) => {
  if (!drag) return;
  yaw += (e.clientX - drag.x) * 0.006;
  pitch = Math.max(-1.45, Math.min(1.45, pitch + (e.clientY - drag.y) * 0.006));
  drag.x = e.clientX; drag.y = e.clientY;
  draw3d();
});
window.addEventListener('mouseup', () => { drag = null; c3d.style.cursor = 'grab'; });
c3d.addEventListener('wheel', (e) => {
  e.preventDefault();
  zoom = Math.max(0.2, Math.min(8, zoom * Math.exp(-e.deltaY * 0.001)));
  draw3d();
}, { passive: false });
document.getElementById('hideGround').addEventListener('change', draw3d);
document.getElementById('btnReset').addEventListener('click', () => { yaw = -0.7; pitch = 0.75; zoom = 1; draw3d(); });

function saveCanvas(cv, name) {
  cv.toBlob((b) => {
    const a = document.createElement('a');
    a.href = URL.createObjectURL(b); a.download = name; a.click();
    setTimeout(() => URL.revokeObjectURL(a.href), 3000);
  });
}
document.getElementById('btnPng2d').addEventListener('click', () => saveCanvas(c2d, 'lio_map_2d.png'));
document.getElementById('btnPng3d').addEventListener('click', () => saveCanvas(c3d, 'lio_map_3d.png'));

document.getElementById('res').textContent = MAP.res.toFixed(2);
document.getElementById('pcnt').textContent = CLOUD.total.toLocaleString();
document.getElementById('info').textContent =
  '2D 栅格 ' + MAP.w + '×' + MAP.h + ' | 3D 点云 ' + CLOUD.total.toLocaleString() +
  ' 点（显示 ' + N.toLocaleString() + '，z ' + CLOUD.zmin.toFixed(2) + ' ~ ' + CLOUD.zmax.toFixed(2) + ' m）';

let rsz = null;
window.addEventListener('resize', () => { clearTimeout(rsz); rsz = setTimeout(() => { draw2d(); draw3d(); }, 100); });
draw2d();
draw3d();
</script>
</body>
</html>
'''


if __name__ == '__main__':
    main()
