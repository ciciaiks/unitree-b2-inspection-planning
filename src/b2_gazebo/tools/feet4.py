#!/usr/bin/env python3
"""四足世界坐标采样：输出每只脚在"着地段"的世界 x 漂移量，判断是否在划水。"""
import time
import rclpy
from rclpy.node import Node
import tf2_ros
from nav_msgs.msg import Odometry

LEGS = ['FL', 'FR', 'RL', 'RR']
data = {l: [] for l in LEGS}
body = []
t_sim = None


class S(Node):
    def __init__(self):
        super().__init__('feet4')
        self.buf = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buf, self)
        self.t = None
        self.bx = None
        self.create_subscription(Odometry, '/odom', self.o, 10)

    def o(self, m):
        self.t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        self.bx = m.pose.pose.position.x

    def sample(self):
        if self.t is None:
            return
        body.append((self.t, self.bx))
        for l in LEGS:
            try:
                tr = self.buf.lookup_transform('odom', l + '_foot', rclpy.time.Time())
                p = tr.transform.translation
                data[l].append((self.t, p.x, p.y, p.z))
            except Exception:
                pass


rclpy.init()
n = S()
t0 = time.time()
while time.time() - t0 < 1.5:
    rclpy.spin_once(n, timeout_sec=0.05)
while n.t is None:
    rclpy.spin_once(n, timeout_sec=0.05)
ts = n.t
while True:
    rclpy.spin_once(n, timeout_sec=0.005)
    n.sample()
    if n.t - ts > 3.0:
        break
rclpy.shutdown()

print('机身位移 %.3f m' % (body[-1][1] - body[0][1]))
for l in LEGS:
    d = data[l]
    if not d:
        print(l, 'no data')
        continue
    # 找 z 最低的一段（着地）
    zmin = min(p[3] for p in d)
    ground = [p for p in d if p[3] < zmin + 0.05]
    if len(ground) < 8:
        print('%s 着地样本太少 (%d)' % (l, len(ground)))
        continue
    # 找最长的连续段
    best, cur = [], [ground[0]]
    for a, b in zip(ground, ground[1:]):
        if b[0] - a[0] < 0.05:
            cur.append(b)
        else:
            if len(cur) > len(best):
                best = cur
            cur = [b]
    if len(cur) > len(best):
        best = cur
    xs = [p[1] for p in best]
    dt = best[-1][0] - best[0][0]
    print('%s: 段长 %.2f s, 世界x %.3f→%.3f (漂移 %+.3f m), 平均 %+.2f m/s'
          % (l, dt, xs[0], xs[-1], xs[-1] - xs[0], (xs[-1] - xs[0]) / dt if dt else 0))
