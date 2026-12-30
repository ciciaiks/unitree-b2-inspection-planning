#!/usr/bin/env python3
"""2D 占用栅格：多种数据源（最终启动只用 raw3d；其余为早期实验模式）

map_source = 'raw'   （原始模式）
    /scan + FAST-LIO /Odometry 自己做射线投射；用 log-odds 概率占据。

map_source = 'raw3d'（推荐：FAST-LIO 位姿 + 完整 3D 点云投影）
    直接用 /cloud_registered 的完整 3D 点云（camera_init 系），
    高度带（默认世界 0.25~1.5 m）内所有点都标为占用——不再只取每条射线最近点；
    用带内点的 2D 射线标自由空间（低矮物体后面能被上方射线判空），占用优先，
    不依赖 2D 后端，不给 LIO 位姿引入额外误差。

map_source = 'slam'  （历史实验：回环后端 /map 镜像）
    订阅 slam_toolbox 的 /map，转存到 /lio_map 并提供保存服务。

map_source = 'slam3d'（历史实验：3D 点云投影 + 回环位姿）
    订阅 /cloud_registered（完整 3D 点云，camera_init 系），
    用 slam_toolbox 发布的 map -> camera_init 回环位姿变换到 map 系；
    高度带（默认世界 0.25~1.5 m）内的所有点都标为占用（不再只取每条射线最近点），
    沿每条点射线做 log-odds 自由空间更新——低矮物体后面能被上方射线判空，减少灰色盲区。

发布：
  /lio_map     nav_msgs/OccupancyGrid
服务：
  /save_lio_map  std_srvs/Trigger  -> 保存 PGM + YAML
"""

import math
import os
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy

from sensor_msgs.msg import LaserScan, PointCloud2
from nav_msgs.msg import Odometry, OccupancyGrid
from std_srvs.srv import Trigger

try:
    from tf2_ros import Buffer, TransformListener
except Exception:  # pragma: no cover
    Buffer = None
    TransformListener = None


def quat_to_matrix(x, y, z, w):
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], dtype=np.float64)


class B2LioMap(Node):
    def __init__(self):
        super().__init__('b2_lio_map')

        self.res = float(self.declare_parameter('resolution', 0.10).value)
        self.xmin = float(self.declare_parameter('xmin', -31.5).value)
        self.xmax = float(self.declare_parameter('xmax', 31.5).value)
        self.ymin = float(self.declare_parameter('ymin', -23.5).value)
        self.ymax = float(self.declare_parameter('ymax', 23.5).value)
        self.offset_x = float(self.declare_parameter('lidar_offset_x', 0.34218).value)
        self.offset_y = float(self.declare_parameter('lidar_offset_y', 0.0).value)
        self.odom_topic = str(self.declare_parameter('odom_topic', '/Odometry').value)
        self.scan_topic = str(self.declare_parameter('scan_topic', '/scan').value)
        self.cloud_topic = str(self.declare_parameter('cloud_topic', '/cloud_registered').value)
        self.map_topic = str(self.declare_parameter('map_topic', '/lio_map').value)
        self.map_dir = str(self.declare_parameter('map_dir', os.path.expanduser('~/b2_ws/maps')).value)
        self.map_name = str(self.declare_parameter('map_name', 'factory_map_lio').value)
        self.map_source = str(self.declare_parameter('map_source', 'raw').value)
        self.save_on_shutdown = bool(self.declare_parameter('save_on_shutdown', True).value)

        # 概率占据参数
        self.log_odds_hit = float(self.declare_parameter('log_odds_hit', 0.85).value)
        self.log_odds_miss = float(self.declare_parameter('log_odds_miss', 0.45).value)
        self.log_odds_max = float(self.declare_parameter('log_odds_max', 4.0).value)
        self.occ_threshold = float(self.declare_parameter('occ_threshold', 0.5).value)
        self.free_threshold = float(self.declare_parameter('free_threshold', -0.5).value)

        # slam3d 模式参数
        self.height_min = float(self.declare_parameter('height_min', 0.25).value)
        self.height_max = float(self.declare_parameter('height_max', 1.50).value)
        self.ground_z = float(self.declare_parameter('ground_z', -0.50).value)
        self.cloud_interval = float(self.declare_parameter('cloud_interval', 0.20).value)
        self.ray_stride = int(self.declare_parameter('ray_stride', 2).value)
        # raw3d 保存/显示清理：裁外圈灰边 + 把被障碍围住的未知并入占用
        self.clean_publish = bool(self.declare_parameter('clean_publish', True).value)
        self.clean_on_save = bool(self.declare_parameter('clean_on_save', True).value)
        self.clean_dilate = int(self.declare_parameter('clean_dilate', 2).value)
        self.crop_margin = int(self.declare_parameter('crop_margin', 5).value)
        self.clean_period = float(self.declare_parameter('clean_period', 2.0).value)
        self.last_clean = -1e9
        self.clean_msg = None

        self.W = int(round((self.xmax - self.xmin) / self.res))
        self.H = int(round((self.ymax - self.ymin) / self.res))
        self.logodds = np.zeros((self.H, self.W), dtype=np.float32)
        # raw3d 模式：占用/空闲的布尔证据（占用优先）
        self.hit = np.zeros((self.H, self.W), dtype=bool)
        self.free_seen = np.zeros((self.H, self.W), dtype=bool)

        self.ox = 0.0
        self.oy = 0.0
        self.oyaw = 0.0
        self.have_odom = False
        self.scans = 0
        self.slam_map = None
        self.slam_count = 0
        self.last_process = -1e9

        self.pub = self.create_publisher(OccupancyGrid, self.map_topic, 1)
        self.srv = self.create_service(Trigger, '/save_lio_map', self.on_save)

        if self.map_source == 'slam':
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.create_subscription(OccupancyGrid, '/map', self.on_slam_map, qos)
        elif self.map_source == 'slam3d':
            self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud3d, 10)
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
        elif self.map_source == 'raw3d':
            self.create_subscription(PointCloud2, self.cloud_topic, self.on_cloud3d_raw, 10)
            self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        else:
            self.create_subscription(LaserScan, self.scan_topic, self.on_scan, 10)
            self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)

        self.create_timer(1.0, self.publish_map)

    # ---------------- slam_toolbox 地图（镜像模式） ----------------
    def on_slam_map(self, msg: OccupancyGrid):
        self.slam_map = msg
        self.slam_count += 1

    # ---------------- raw 模式回调 ----------------
    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.ox, self.oy = p.x, p.y
        self.oyaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                               1 - 2 * (q.y * q.y + q.z * q.z))
        self.have_odom = True

    def on_scan(self, msg: LaserScan):
        if not self.have_odom:
            return
        self.scans += 1
        ranges = np.array(msg.ranges, dtype=np.float32)
        if ranges.size == 0:
            return
        ang = msg.angle_min + np.arange(ranges.size) * msg.angle_increment

        finite = np.isfinite(ranges) & (ranges > msg.range_min) & (ranges < msg.range_max)
        if not finite.any():
            return

        # 取每隔 2 个波束，降低计算量
        idx = np.nonzero(finite)[0][::2]
        rng = ranges[idx]
        a = ang[idx]

        c, s = math.cos(self.oyaw), math.sin(self.oyaw)
        sx = self.ox + c * self.offset_x - s * self.offset_y
        sy = self.oy + s * self.offset_x + c * self.offset_y
        wa = a + self.oyaw
        ex = sx + rng * np.cos(wa)
        ey = sy + rng * np.sin(wa)

        step = self.res * 0.7
        nsteps = int(np.ceil(rng.max() / step)) + 1
        j = np.arange(nsteps)[:, None] * step
        mask = j < (rng[None, :] - 0.5 * self.res)
        xs = np.broadcast_to(sx, (nsteps, rng.size)) + j * np.cos(wa)[None, :]
        ys = np.broadcast_to(sy, (nsteps, rng.size)) + j * np.sin(wa)[None, :]
        cc = ((xs - self.xmin) / self.res).astype(np.int32)
        rr = ((ys - self.ymin) / self.res).astype(np.int32)
        inside = (mask & (cc >= 0) & (cc < self.W) & (rr >= 0) & (rr < self.H))
        if inside.any():
            flat = np.unique(rr[inside].astype(np.int64) * self.W + cc[inside].astype(np.int64))
            self.logodds.flat[flat] -= self.log_odds_miss
            np.clip(self.logodds, -self.log_odds_max, self.log_odds_max, out=self.logodds)

        ec = ((ex - self.xmin) / self.res).astype(np.int32)
        er = ((ey - self.ymin) / self.res).astype(np.int32)
        ok = (ec >= 0) & (ec < self.W) & (er >= 0) & (er < self.H)
        if ok.any():
            flat = np.unique(er[ok].astype(np.int64) * self.W + ec[ok].astype(np.int64))
            self.logodds.flat[flat] += self.log_odds_hit
            np.clip(self.logodds, -self.log_odds_max, self.log_odds_max, out=self.logodds)

    # ---------------- slam3d：完整 3D 点云投影 + 回环位姿 ----------------
    def on_cloud3d(self, msg: PointCloud2):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_process < self.cloud_interval:
            return
        n = msg.width * msg.height
        if n == 0:
            return
        fields = {f.name: f.offset for f in msg.fields}
        if not all(k in fields for k in ('x', 'y', 'z')):
            return
        try:
            tfc = self.tf_buffer.lookup_transform('map', 'camera_init', rclpy.time.Time())
            tfb = self.tf_buffer.lookup_transform('map', 'body', rclpy.time.Time())
        except Exception:
            return
        self.last_process = now

        dt = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': ['<f4', '<f4', '<f4'],
            'offsets': [fields['x'], fields['y'], fields['z']],
            'itemsize': msg.point_step,
        })
        arr = np.frombuffer(msg.data, dtype=dt, count=n)
        pts = np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float64)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if pts.shape[0] == 0:
            return
        self.scans += 1

        # camera_init -> map（slam_toolbox 回环后的修正）
        q = tfc.transform.rotation
        R = quat_to_matrix(q.x, q.y, q.z, q.w)
        t = tfc.transform.translation
        pts = pts @ R.T + np.array([t.x, t.y, t.z])

        zlo = self.ground_z + self.height_min
        zhi = self.ground_z + self.height_max
        band = (pts[:, 2] > zlo) & (pts[:, 2] < zhi)
        P = pts[band]
        if P.shape[0] == 0:
            return

        # 传感器原点（map 系）：body 位置 + 旋转后的雷达安装偏移
        tb = tfb.transform
        qb = tb.rotation
        yaw = math.atan2(2 * (qb.w * qb.z + qb.x * qb.y),
                         1 - 2 * (qb.y * qb.y + qb.z * qb.z))
        sx = tb.translation.x + math.cos(yaw) * self.offset_x - math.sin(yaw) * self.offset_y
        sy = tb.translation.y + math.sin(yaw) * self.offset_x + math.cos(yaw) * self.offset_y

        # 占用：高度带内所有点
        cc = ((P[:, 0] - self.xmin) / self.res).astype(np.int32)
        rr = ((P[:, 1] - self.ymin) / self.res).astype(np.int32)
        ok = (cc >= 0) & (cc < self.W) & (rr >= 0) & (rr < self.H)
        if ok.any():
            flat = np.unique(rr[ok].astype(np.int64) * self.W + cc[ok].astype(np.int64))
            self.logodds.flat[flat] += self.log_odds_hit

        # 空闲：对带内点做 2D 射线（物体上方/下方能穿过的射线会把后面格子判空）
        Q = P[::self.ray_stride, :2]
        dx = Q[:, 0] - sx
        dy = Q[:, 1] - sy
        dist = np.hypot(dx, dy)
        valid = dist > (2.0 * self.res)
        if valid.any():
            dx = dx[valid]
            dy = dy[valid]
            dist = dist[valid]
            ux = dx / dist
            uy = dy / dist
            step = self.res * 0.7
            nsteps = int(np.ceil(dist.max() / step)) + 1
            j = np.arange(nsteps)[:, None] * step
            mask = j < (dist[None, :] - 0.5 * self.res)
            xs = sx + j * ux[None, :]
            ys = sy + j * uy[None, :]
            fc = ((xs - self.xmin) / self.res).astype(np.int32)
            fr = ((ys - self.ymin) / self.res).astype(np.int32)
            inside = (mask & (fc >= 0) & (fc < self.W) & (fr >= 0) & (fr < self.H))
            if inside.any():
                flat = np.unique(fr[inside].astype(np.int64) * self.W + fc[inside].astype(np.int64))
                self.logodds.flat[flat] -= self.log_odds_miss
        np.clip(self.logodds, -self.log_odds_max, self.log_odds_max, out=self.logodds)

    # ---------------- raw3d：FAST-LIO 位姿 + 完整 3D 点云投影 ----------------
    def on_cloud3d_raw(self, msg: PointCloud2):
        now = self.get_clock().now().nanoseconds * 1e-9
        if now - self.last_process < self.cloud_interval:
            return
        if not self.have_odom:
            return
        n = msg.width * msg.height
        if n == 0:
            return
        fields = {f.name: f.offset for f in msg.fields}
        if not all(k in fields for k in ('x', 'y', 'z')):
            return
        self.last_process = now

        dt = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': ['<f4', '<f4', '<f4'],
            'offsets': [fields['x'], fields['y'], fields['z']],
            'itemsize': msg.point_step,
        })
        arr = np.frombuffer(msg.data, dtype=dt, count=n)
        pts = np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float64)
        pts = pts[np.isfinite(pts).all(axis=1)]
        if pts.shape[0] == 0:
            return
        self.scans += 1

        zlo = self.ground_z + self.height_min
        zhi = self.ground_z + self.height_max
        P = pts[(pts[:, 2] > zlo) & (pts[:, 2] < zhi)]
        if P.shape[0] == 0:
            return

        # 占用：高度带内所有点都标
        cc = ((P[:, 0] - self.xmin) / self.res).astype(np.int32)
        rr = ((P[:, 1] - self.ymin) / self.res).astype(np.int32)
        ok = (cc >= 0) & (cc < self.W) & (rr >= 0) & (rr < self.H)
        if ok.any():
            self.hit[rr[ok], cc[ok]] = True

        # 空闲：以带内点为端点做 2D 射线
        sx = self.ox + math.cos(self.oyaw) * self.offset_x - math.sin(self.oyaw) * self.offset_y
        sy = self.oy + math.sin(self.oyaw) * self.offset_x + math.cos(self.oyaw) * self.offset_y
        Q = P[::self.ray_stride, :2]
        dx = Q[:, 0] - sx
        dy = Q[:, 1] - sy
        dist = np.hypot(dx, dy)
        valid = dist > (2.0 * self.res)
        if valid.any():
            dx = dx[valid]
            dy = dy[valid]
            dist = dist[valid]
            ux = dx / dist
            uy = dy / dist
            step = self.res * 0.7
            nsteps = int(np.ceil(dist.max() / step)) + 1
            j = np.arange(nsteps)[:, None] * step
            mask = j < (dist[None, :] - 0.5 * self.res)
            xs = sx + j * ux[None, :]
            ys = sy + j * uy[None, :]
            fc = ((xs - self.xmin) / self.res).astype(np.int32)
            fr = ((ys - self.ymin) / self.res).astype(np.int32)
            inside = (mask & (fc >= 0) & (fc < self.W) & (fr >= 0) & (fr < self.H))
            if inside.any():
                self.free_seen[fr[inside], fc[inside]] = True

    # ---------------- 发布 ----------------
    @staticmethod
    def _dilate(m, n):
        for _ in range(n):
            d = m.copy()
            d[1:, :] |= m[:-1, :]
            d[:-1, :] |= m[1:, :]
            d[:, 1:] |= m[:, :-1]
            d[:, :-1] |= m[:, 1:]
            d[:-1, :-1] |= m[1:, 1:]
            d[1:, 1:] |= m[:-1, :-1]
            d[:-1, 1:] |= m[1:, :-1]
            d[1:, :-1] |= m[:-1, 1:]
            m = d
        return m

    def _clean(self, occ, free, dilate, margin):
        """裁到占用 bbox + 边距；把被障碍围住的未知区域并入占用（只对 raw3d 用）。"""
        H, W = occ.shape
        occ_d = self._dilate(occ, dilate) if dilate > 0 else occ
        reach = np.zeros((H, W), dtype=bool)
        q = deque()
        for c in range(W):
            for r in (0, H - 1):
                if not occ_d[r, c] and not reach[r, c]:
                    reach[r, c] = True
                    q.append((r, c))
        for r in range(H):
            for c in (0, W - 1):
                if not occ_d[r, c] and not reach[r, c]:
                    reach[r, c] = True
                    q.append((r, c))
        while q:
            r, c = q.popleft()
            for dr, dc in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                rr, cc = r + dr, c + dc
                if 0 <= rr < H and 0 <= cc < W and not occ_d[rr, cc] and not reach[rr, cc]:
                    reach[rr, cc] = True
                    q.append((rr, cc))
        fill = (~occ) & (~free) & (~reach)
        occ2 = occ | fill
        free2 = free & ~occ2
        ys, xs = np.nonzero(occ2)
        if ys.size == 0:
            return occ2, free2, 0, 0
        r0 = max(0, int(ys.min()) - margin)
        r1 = min(H, int(ys.max()) + margin + 1)
        c0 = max(0, int(xs.min()) - margin)
        c1 = min(W, int(xs.max()) + margin + 1)
        return occ2[r0:r1, c0:c1], free2[r0:r1, c0:c1], c0, r0

    def build_msg(self):
        if self.map_source == 'raw3d':
            occ, free, c0, r0 = self._clean(
                self.hit, self.free_seen, self.clean_dilate, self.crop_margin)
            data = np.full(occ.shape, -1, dtype=np.int8)
            data[free & ~occ] = 0
            data[occ] = 100
            m = OccupancyGrid()
            m.header.stamp = self.get_clock().now().to_msg()
            m.header.frame_id = 'camera_init'
            m.info.resolution = self.res
            m.info.width = int(occ.shape[1])
            m.info.height = int(occ.shape[0])
            m.info.origin.position.x = self.xmin + c0 * self.res
            m.info.origin.position.y = self.ymin + r0 * self.res
            m.info.origin.position.z = 0.0
            m.info.origin.orientation.w = 1.0
            m.data = data.ravel().tolist()
            return m
        data = np.full((self.H, self.W), -1, dtype=np.int8)
        data[self.logodds > self.occ_threshold] = 100
        data[self.logodds < self.free_threshold] = 0
        m = OccupancyGrid()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'map' if self.map_source == 'slam3d' else 'camera_init'
        m.info.resolution = self.res
        m.info.width = self.W
        m.info.height = self.H
        m.info.origin.position.x = self.xmin
        m.info.origin.position.y = self.ymin
        m.info.origin.position.z = 0.0
        m.info.origin.orientation.w = 1.0
        m.data = data.ravel().tolist()
        return m

    def publish_map(self):
        if self.map_source == 'slam':
            if self.slam_map is not None:
                self.pub.publish(self.slam_map)
        elif self.map_source == 'raw3d' and self.clean_publish:
            now = self.get_clock().now().nanoseconds * 1e-9
            if self.clean_msg is None or (now - self.last_clean) >= self.clean_period:
                self.clean_msg = self.build_msg()
                self.last_clean = now
            self.pub.publish(self.clean_msg)
        else:
            self.pub.publish(self.build_msg())

    # ---------------- 保存 ----------------
    def on_save(self, req, res):
        path = self.save_files()
        res.success = path is not None
        res.message = path or 'save failed'
        return res

    def _write_files(self, img, res, x0, y0, yaw, note):
        os.makedirs(self.map_dir, exist_ok=True)
        pgm = os.path.join(self.map_dir, self.map_name + '.pgm')
        with open(pgm, 'wb') as f:
            f.write(b'P5\n')
            f.write(('%d %d\n' % (img.shape[1], img.shape[0])).encode())
            f.write(b'255\n')
            f.write(img.tobytes())
        yml = os.path.join(self.map_dir, self.map_name + '.yaml')
        with open(yml, 'w') as f:
            f.write('image: %s.pgm\n' % self.map_name)
            f.write('mode: trinary\n')
            f.write('resolution: %.4f\n' % res)
            f.write('origin: [%.3f, %.3f, %.3f]\n' % (x0, y0, yaw))
            f.write('negate: 0\n')
            f.write('occupied_thresh: 0.65\n')
            f.write('free_thresh: 0.196\n')
        msg = 'saved %s (%s)' % (pgm, note)
        self.get_logger().info(msg)
        return msg

    def save_files(self):
        try:
            if self.map_source == 'slam':
                return self._save_slam()
            return self._save_raw()
        except Exception as e:
            self.get_logger().error('save failed: %s' % e)
            return None

    def _save_raw(self):
        if self.map_source == 'raw3d':
            if self.clean_on_save:
                occ, free, c0, r0 = self._clean(
                    self.hit, self.free_seen, self.clean_dilate, self.crop_margin)
                x0 = self.xmin + c0 * self.res
                y0 = self.ymin + r0 * self.res
            else:
                occ = self.hit
                free = self.free_seen & ~occ
                x0, y0 = self.xmin, self.ymin
            img = np.full(occ.shape, 205, dtype=np.uint8)
            img[free & ~occ] = 254
            img[occ] = 0
            note = '%d clouds, 3d projection' % self.scans
            img = np.flipud(img)
            return self._write_files(img, self.res, x0, y0, 0.0, note)
        img = np.full((self.H, self.W), 205, dtype=np.uint8)
        img[self.logodds < self.free_threshold] = 254
        img[self.logodds > self.occ_threshold] = 0
        note = '%d scans, log-odds' % self.scans
        img = np.flipud(img)
        return self._write_files(img, self.res, self.xmin, self.ymin, 0.0, note)

    def _save_slam(self):
        if self.slam_map is None:
            return None
        m = self.slam_map
        w, h = m.info.width, m.info.height
        data = np.array(m.data, dtype=np.int16).reshape(h, w)
        prob = data.astype(np.float32) / 100.0
        img = np.full((h, w), 205, dtype=np.uint8)   # unknown（含 -1）
        valid = data >= 0
        img[valid & (prob < 0.196)] = 254             # free
        img[valid & (prob > 0.65)] = 0                # occupied
        img = np.flipud(img)
        q = m.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return self._write_files(img, m.info.resolution,
                                 m.info.origin.position.x, m.info.origin.position.y,
                                 yaw, 'slam_toolbox map %dx%d, %d updates' % (w, h, self.slam_count))


def main():
    rclpy.init()
    node = B2LioMap()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    if node.save_on_shutdown:
        node.save_files()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
