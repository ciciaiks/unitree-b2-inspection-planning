#!/usr/bin/env python3
"""B2 仿真 FAST-LIO2 输入适配器。

Gazebo 的 3D 雷达输出是「无逐点时间、无 ring」的 PointCloud2，
FAST-LIO2 的 velodyne 分支按 PCL 的 velodyne_ros::Point
(x, y, z, intensity, time, ring) 读取，需要补字段：

  /b2/lio/points_raw  ->  /b2/lio/points   （补 intensity / time / ring）
  /b2/lio/imu_raw     ->  /b2/lio/imu      （原样转发）
  /b2/lio/points      ->  /scan            （按高度带压成 2D 激光，给 Nav2 / 保险杠）

time：仿真一帧是"瞬时快照"，没有扫描过程，因此逐点时间置 0（最后一ms 置 1 微秒
只是为了触发 FAST-LIO 的 given_offset_time 分支，避免它用 yaw 反推逐点时间）。
"""

import math
import struct

import numpy as np
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import PointCloud2, PointField, LaserScan, Imu
from std_msgs.msg import Header


class B2LioAdapter(Node):
    def __init__(self):
        super().__init__('b2_lio_adapter')

        self.cloud_in = str(self.declare_parameter(
            'cloud_in', '/b2/lio/points_raw').value)
        self.cloud_out = str(self.declare_parameter(
            'cloud_out', '/b2/lio/points').value)
        self.imu_in = str(self.declare_parameter(
            'imu_in', '/b2/lio/imu_raw').value)
        self.imu_out = str(self.declare_parameter(
            'imu_out', '/b2/lio/imu').value)
        self.scan_out = str(self.declare_parameter(
            'scan_out', '/scan').value)
        self.scan_body_out = str(self.declare_parameter(
            'scan_body_out', '/scan_body').value)
        self.lidar_offset_x = float(self.declare_parameter(
            'lidar_offset_x', 0.34218).value)
        self.lidar_offset_y = float(self.declare_parameter(
            'lidar_offset_y', 0.0).value)

        self.min_range = float(self.declare_parameter('min_range', 1.00).value)
        self.scan_zmin = float(self.declare_parameter('scan_zmin', -0.45).value)
        self.scan_zmax = float(self.declare_parameter('scan_zmax', 0.80).value)
        self.scan_range_min = float(self.declare_parameter(
            'scan_range_min', 0.30).value)
        self.scan_range_max = float(self.declare_parameter(
            'scan_range_max', 40.0).value)
        self.scan_bins = int(self.declare_parameter('scan_bins', 720).value)

        self.pub_cloud = self.create_publisher(PointCloud2, self.cloud_out, 10)
        self.pub_imu = self.create_publisher(Imu, self.imu_out, 20)
        self.pub_scan = self.create_publisher(LaserScan, self.scan_out, 10)
        # body 系扫描：保留给历史 2D 回环实验（最终主分支链路不使用）
        self.pub_scan_body = self.create_publisher(LaserScan, self.scan_body_out, 10)

        self.create_subscription(PointCloud2, self.cloud_in, self.on_cloud, 10)
        self.create_subscription(Imu, self.imu_in, self.on_imu, 50)

        self._n_cloud = 0

    # ---------------- 点云 ----------------
    def on_cloud(self, msg: PointCloud2):
        fields = {f.name: f for f in msg.fields}
        if not all(k in fields for k in ('x', 'y', 'z')):
            return
        n = msg.width * msg.height
        if n == 0:
            return
        data = msg.data
        step = msg.point_step
        ox = fields['x'].offset
        oy = fields['y'].offset
        oz = fields['z'].offset

        pts = []
        for i in range(n):
            o = i * step
            x = struct.unpack_from('<f', data, o + ox)[0]
            y = struct.unpack_from('<f', data, o + oy)[0]
            z = struct.unpack_from('<f', data, o + oz)[0]
            if not (math.isfinite(x) and math.isfinite(y) and math.isfinite(z)):
                continue
            if x == 0.0 and y == 0.0 and z == 0.0:
                continue
            if math.sqrt(x * x + y * y + z * z) < self.min_range:
                continue     # 自身腿/机身
            pts.append((x, y, z))

        if not pts:
            return
        self._n_cloud += 1

        # 补字段：x y z intensity time ring
        out = bytearray()
        last = len(pts) - 1
        for i, (x, y, z) in enumerate(pts):
            # ring = 垂直角落在 16 线里的编号
            r = math.hypot(x, y)
            elev = math.atan2(z, r)
            ring = int(round((elev + 0.2618) / (2 * 0.2618) * 15.0))
            ring = max(0, min(15, ring))
            t = 1e-6 if i == last else 0.0     # 触发 given_offset_time
            out += struct.pack('<fffffHH', x, y, z, 1.0, t, ring, 0)  # 每点 24 字节

        cloud = PointCloud2()
        cloud.header = Header(stamp=msg.header.stamp, frame_id=msg.header.frame_id)
        cloud.height = 1
        cloud.width = len(pts)
        cloud.is_bigendian = False
        cloud.point_step = 24
        cloud.row_step = 24 * len(pts)
        cloud.is_dense = False
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name='intensity', offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name='time', offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name='ring', offset=20, datatype=PointField.UINT16, count=1),
        ]
        cloud.data = bytes(out)
        self.pub_cloud.publish(cloud)

        self._publish_scan(pts, msg.header)

    # ---------------- 2D 扫描 ----------------
    def _publish_scan(self, pts, header):
        bins = self.scan_bins
        ang_min = -math.pi
        ang_max = math.pi
        step = (ang_max - ang_min) / bins

        def make(ox, oy, frame):
            ranges = np.full(bins, np.inf)
            for (x, y, z) in pts:
                if z < self.scan_zmin or z > self.scan_zmax:
                    continue
                rx = x - ox
                ry = y - oy
                r = math.hypot(rx, ry)
                if r < self.scan_range_min or r > self.scan_range_max:
                    continue
                a = math.atan2(ry, rx)
                k = int((a - ang_min) / step)
                if 0 <= k < bins and r < ranges[k]:
                    ranges[k] = r
            scan = LaserScan()
            scan.header = Header(stamp=header.stamp, frame_id=frame)
            scan.angle_min = ang_min
            scan.angle_max = ang_max - step
            scan.angle_increment = step
            scan.time_increment = 0.0
            scan.scan_time = 0.0
            scan.range_min = self.scan_range_min
            scan.range_max = self.scan_range_max
            scan.ranges = ranges.tolist()
            scan.intensities = []
            return scan

        # lidar_link 系（Nav2 / 调试用）
        self.pub_scan.publish(make(0.0, 0.0, header.frame_id))
        # body 系（= IMU/base_link 系，历史 2D 回环实验用）
        self.pub_scan_body.publish(
            make(self.lidar_offset_x, self.lidar_offset_y, 'body'))

    # ---------------- IMU ----------------
    def on_imu(self, msg: Imu):
        self.pub_imu.publish(msg)


def main():
    rclpy.init()
    node = B2LioAdapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
