#!/usr/bin/env python3
"""高频（~50Hz）打印单脚世界轨迹，直接看支撑期是否水平。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

rows = []


class S(Node):
    def __init__(self):
        super().__init__('trace')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.t = None
        self.bx = 0.0
        self.create_subscription(Odometry, '/odom', self.o, 10)

    def o(self, m):
        self.t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.bx = m.pose.pose.position.x


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)
while n.t is None:
    rclpy.spin_once(n, timeout_sec=0.05)
ts = n.t
last = -1
while True:
    rclpy.spin_once(n, timeout_sec=0.002)
    if n.t - last < 0.05:
        continue
    last = n.t
    try:
        tr = n.buf.lookup_transform('odom', 'FL_foot', rclpy.time.Time())
        p = tr.transform.translation
        rows.append((n.t - ts, p.x, p.z))
    except Exception:
        pass
    if n.t - ts > 2.2:
        break
rclpy.shutdown()

for t, x, z in rows:
    bar = '#' * int(max(0, min(1, (z + 0.05) / 0.2)) * 30)
    print('%5.2f  x=%7.3f  z=%7.3f  %s' % (t, x, z, bar))
