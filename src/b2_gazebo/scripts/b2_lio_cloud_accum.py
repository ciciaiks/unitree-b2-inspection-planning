#!/usr/bin/env python3
"""把 FAST-LIO 的 /cloud_registered 累计成三维地图（体素去重）。

FAST-LIO 的 /cloud_registered 只是**当前一帧**的点云（16 线、point_filter_num=2 时
每帧约 2 千点），单帧显示必然稀疏。文档网页右图的“累计三维结构”是 map_view.py
把多帧累计到 SQLite 再增量给浏览器；这里用等价的轻量节点：

  /cloud_registered  ->  体素去重（默认 0.10 m）  ->  /b2/lio/map_accum（默认 1 Hz）

服务 /save_lio_pcd 可把累计结果保存为 PCD。
"""

import os

import numpy as np
import rclpy
from rclpy.node import Node

from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from std_srvs.srv import Trigger


class B2LioCloudAccum(Node):
    def __init__(self):
        super().__init__('b2_lio_cloud_accum')

        self.cloud_topic = str(self.declare_parameter(
            'cloud_topic', '/cloud_registered').value)
        self.map_topic = str(self.declare_parameter(
            'map_topic', '/b2/lio/map_accum').value)
        self.voxel = float(self.declare_parameter('voxel_size', 0.10).value)
        self.publish_period = float(self.declare_parameter(
            'publish_period', 1.0).value)
        self.save_dir = str(self.declare_parameter(
            'save_dir', os.path.expanduser('~/b2_ws/maps')).value)
        self.save_name = str(self.declare_parameter(
            'save_name', 'factory_map_lio_3d').value)

        self.keys = set()
        self.pts = []          # 列表，每项 (x, y, z)
        self.msg_count = 0

        self.pub = self.create_publisher(PointCloud2, self.map_topic, 1)
        self.create_subscription(PointCloud2, self.cloud_topic,
                                 self.on_cloud, 10)
        self.create_timer(self.publish_period, self.publish_map)
        self.srv = self.create_service(Trigger, '/save_lio_pcd', self.on_save)

    # ---------------- 累计 ----------------
    def on_cloud(self, msg: PointCloud2):
        n = msg.width * msg.height
        if n == 0:
            return
        fields = {f.name: f.offset for f in msg.fields}
        if not all(k in fields for k in ('x', 'y', 'z')):
            return
        dt = np.dtype({
            'names': ['x', 'y', 'z'],
            'formats': ['<f4', '<f4', '<f4'],
            'offsets': [fields['x'], fields['y'], fields['z']],
            'itemsize': msg.point_step,
        })
        arr = np.frombuffer(msg.data, dtype=dt, count=n)
        xyz = np.column_stack([arr['x'], arr['y'], arr['z']]).astype(np.float64)
        xyz = xyz[np.isfinite(xyz).all(axis=1)]
        if xyz.shape[0] == 0:
            return
        self.msg_count += 1

        # 体素编码：0.1 m 时 ±300 m 用 16 位足够，三个方向拼进一个 int64
        q = np.floor(xyz / self.voxel).astype(np.int64)
        # 防越界（正常厂区在 ±100 m 内）
        q = np.clip(q, -32000, 32000)
        codes = ((q[:, 0] + 32000) << 32) | ((q[:, 1] + 32000) << 16) | (q[:, 2] + 32000)
        for code, p in zip(codes.tolist(), xyz.tolist()):
            if code not in self.keys:
                self.keys.add(code)
                self.pts.append(p)

    # ---------------- 发布 ----------------
    def make_msg(self):
        cloud = PointCloud2()
        if not self.pts:
            cloud.header = Header(stamp=self.get_clock().now().to_msg(),
                                  frame_id='camera_init')
            cloud.height = 1
            cloud.width = 0
            cloud.point_step = 12
            cloud.row_step = 0
            cloud.fields = [
                PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
                PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
                PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
            ]
            return cloud
        arr = np.asarray(self.pts, dtype='<f4')
        cloud.header = Header(stamp=self.get_clock().now().to_msg(),
                              frame_id='camera_init')
        cloud.height = 1
        cloud.width = int(arr.shape[0])
        cloud.is_bigendian = False
        cloud.point_step = 12
        cloud.row_step = 12 * int(arr.shape[0])
        cloud.is_dense = True
        cloud.fields = [
            PointField(name='x', offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name='y', offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name='z', offset=8, datatype=PointField.FLOAT32, count=1),
        ]
        cloud.data = arr.tobytes()
        return cloud

    def publish_map(self):
        if self.pts:
            self.pub.publish(self.make_msg())

    # ---------------- 保存 ----------------
    def on_save(self, req, res):
        path = self.save_pcd()
        res.success = path is not None
        res.message = path or 'save failed (no points?)'
        return res

    def save_pcd(self):
        if not self.pts:
            return None
        try:
            os.makedirs(self.save_dir, exist_ok=True)
            arr = np.asarray(self.pts, dtype='<f4')
            n = arr.shape[0]
            path = os.path.join(self.save_dir, self.save_name + '.pcd')
            header = (
                "# .PCD v0.7 - Point Cloud Data file format\n"
                "VERSION 0.7\n"
                "FIELDS x y z\n"
                "SIZE 4 4 4\n"
                "TYPE F F F\n"
                "COUNT 1 1 1\n"
                "WIDTH %d\n"
                "HEIGHT 1\n"
                "VIEWPOINT 0 0 0 1 0 0 0\n"
                "POINTS %d\n"
                "DATA binary\n" % (n, n))
            with open(path, 'wb') as f:
                f.write(header.encode('ascii'))
                f.write(arr.tobytes())
            msg = 'saved %s (%d points, %d scans)' % (path, n, self.msg_count)
            self.get_logger().info(msg)
            return msg
        except Exception as e:
            self.get_logger().error('save pcd failed: %s' % e)
            return None


def main():
    rclpy.init()
    node = B2LioCloudAccum()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
