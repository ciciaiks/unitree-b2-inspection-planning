#!/usr/bin/env python3
"""建图巡游：按固定航点开一圈，给 FAST-LIO2 采集数据用。

基于 /odom（planar_move 的里程计）做简单的 P 控制：
  - 先原地对准目标，再前进；距离 < tol 进入下一个点
  - 走完停下，等待保存地图

默认路线（厂区主干道）：
  (0,-18) -> (0,18) -> (0,0) -> (-26,0) -> (26,0) -> (0,0)
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


class MapTour(Node):
    def __init__(self):
        super().__init__('map_tour')
        self.v_max = float(self.declare_parameter('v_max', 0.35).value)
        self.w_max = float(self.declare_parameter('w_max', 0.8).value)
        self.tol = float(self.declare_parameter('tol', 0.45).value)
        self.start_delay = float(self.declare_parameter('start_delay', 3.0).value)
        self.loop = bool(self.declare_parameter('loop', False).value)

        self.points = [
            (0.0, -18.0),
            (0.0, 18.0),
            (0.0, 0.0),
            (-26.0, 0.0),
            (26.0, 0.0),
            (0.0, 0.0),
        ]

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.have_odom = False
        self.idx = 0
        self.started = False
        self.done = False
        self.t0 = None

        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/odom', self.on_odom, 20)
        self.timer = self.create_timer(0.05, self.tick)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        self.x, self.y = p.x, p.y
        self.yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                              1 - 2 * (q.y * q.y + q.z * q.z))
        self.have_odom = True

    def tick(self):
        if not self.have_odom:
            return
        if self.done:
            self.stop()
            return
        if not self.started:
            self.stop()
            now = self.get_clock().now().nanoseconds / 1e9
            if self.t0 is None:
                self.t0 = now
            if now - self.t0 < self.start_delay:
                return
            self.started = True
            self.get_logger().info('开始巡游，共 %d 个航点' % len(self.points))

        tx, ty = self.points[self.idx]
        dx, dy = tx - self.x, ty - self.y
        dist = math.hypot(dx, dy)
        if dist < self.tol:
            self.idx += 1
            if self.idx >= len(self.points):
                if self.loop:
                    self.idx = 0
                else:
                    self.done = True
                    self.stop()
                    self.get_logger().info('巡游结束')
                    return
            else:
                self.get_logger().info('到达航点 %d，去下一个点' % (self.idx))
            return

        target_yaw = math.atan2(dy, dx)
        err = math.atan2(math.sin(target_yaw - self.yaw),
                         math.cos(target_yaw - self.yaw))
        tw = Twist()
        if abs(err) > 0.5:
            tw.linear.x = 0.0
            tw.angular.z = max(-self.w_max, min(self.w_max, 1.5 * err))
        else:
            tw.linear.x = max(0.08, min(self.v_max, 0.7 * dist))
            tw.angular.z = max(-self.w_max, min(self.w_max, 1.5 * err))
        self.pub.publish(tw)

    def stop(self):
        self.pub.publish(Twist())


def main():
    rclpy.init()
    node = MapTour()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.stop()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
