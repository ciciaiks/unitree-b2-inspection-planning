#!/usr/bin/env python3
"""虚拟保险杠：把 /cmd_vel 变成本地安全的 /cmd_vel_safe。

为什么需要它：
  仿真的 B2 是"运动学底盘"（planar_move 直接设位姿 + 静态刚体），这样永远不会
  侧翻，但也就意味着它不会被墙挡住——手动遥控会穿模。真实巡检机器人不会靠
  碰撞来停车，而是"离障碍太近就停"，这个节点就是这层安全逻辑。

预测模式用 /odom 补偿雷达自身运动，遇到横穿目标停车让行，平时按机身
沿指令圆弧扫过的区域限速。基线模式用四个扇区的最近距离限制平移。
两种模式都以固定频率发布 /cmd_vel_safe，指令超时停车。

参数（都可以用 --ros-args -p 覆盖）：
  predictive                              : 启用预测模式，要求 /odom 和 /scan 同步
  front_margin / back_margin / side_margin : 基线净空阈值，单位 m
  half_length / half_width / lidar_x       : B2 的几何尺寸
  sector_deg                               : 前后扇区的半角（度）
  cmd_timeout                              : 多久没收到指令就发停车
"""

import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from avoidance import CrossingGuard, swept_scale


def _wrap(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class BumperGuard(Node):
    def __init__(self):
        super().__init__('bumper_guard')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('in_topic', '/cmd_vel')
        self.declare_parameter('out_topic', '/cmd_vel_safe')
        self.declare_parameter('front_margin', 0.12)
        self.declare_parameter('back_margin', 0.12)
        self.declare_parameter('side_margin', 0.10)
        self.declare_parameter('half_length', 0.56)
        self.declare_parameter('half_width', 0.28)
        self.declare_parameter('lidar_x', 0.342)
        self.declare_parameter('sector_deg', 25.0)
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('cmd_timeout', 0.5)
        self.declare_parameter('predictive', False)

        self.front_margin = float(self.get_parameter('front_margin').value)
        self.back_margin = float(self.get_parameter('back_margin').value)
        self.side_margin = float(self.get_parameter('side_margin').value)
        self.half_length = float(self.get_parameter('half_length').value)
        self.half_width = float(self.get_parameter('half_width').value)
        self.lidar_x = float(self.get_parameter('lidar_x').value)
        self.sector = math.radians(float(self.get_parameter('sector_deg').value))
        self.cmd_timeout = float(self.get_parameter('cmd_timeout').value)

        self._scan = None
        self._cmd = Twist()
        self._cmd_stamp = None
        self._blocked = ''
        self.predictive = self.get_parameter('predictive').value
        if self.predictive:
            self.motion = CrossingGuard()
            self.poses = deque(maxlen=160)
            self.near = np.empty((0, 2))
            self.create_subscription(Odometry, '/odom', self._odom, qos_profile_sensor_data)

        scan_topic = str(self.get_parameter('scan_topic').value)
        in_topic = str(self.get_parameter('in_topic').value)
        out_topic = str(self.get_parameter('out_topic').value)

        self.pub = self.create_publisher(Twist, out_topic, 10)
        self.create_subscription(LaserScan, scan_topic, self._on_scan,
                                 qos_profile_sensor_data if self.predictive else 10)
        self.create_subscription(Twist, in_topic, self._on_cmd, 10)

        self.create_timer(1.0 / float(self.get_parameter('rate').value), self._tick)
        mode = ('横穿预测与轮廓保护' if self.predictive else
                f'前 {self.front_margin:.2f} m / 后 {self.back_margin:.2f} m / 侧 {self.side_margin:.2f} m')
        self.get_logger().info(f'保险杠已启用 {in_topic} -> {out_topic}（{mode}）')

    # ---------- 回调 ----------
    @staticmethod
    def _time(msg):
        return msg.header.stamp.sec + 1e-9*msg.header.stamp.nanosec

    def _odom(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
        self.poses.append((self._time(msg), (p.position.x, p.position.y, yaw)))

    def _on_scan(self, msg):
        self._scan = msg
        if not self.predictive or not self.poses:
            return
        stamp = self._time(msg)
        when, pose = min(self.poses, key=lambda item: abs(item[0]-stamp))
        if abs(when-stamp) > .08:
            return
        ranges = np.asarray(msg.ranges)
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        if not np.any(valid):
            return
        idx = np.flatnonzero(valid & (ranges <= 8.))
        angles = msg.angle_min + idx*msg.angle_increment
        points = np.column_stack((ranges[idx]*np.cos(angles)+self.lidar_x,
                                  ranges[idx]*np.sin(angles)))
        self.near = points[np.linalg.norm(points, axis=1) < 1.65]
        self.motion.observe(stamp, points, pose)

    def _guard(self, now, vx, vy, wz):
        cmd = Twist()
        if not 0 <= now-self.motion.last_scan <= .35:
            reason = '传感器数据过期'
        elif self.motion.yielding(now):
            reason = '横穿让行'
        else:
            factor = swept_scale(self.near, vx, vy, wz, self.half_length, self.half_width)
            reason = '轮廓保护' if factor < .999 else ''
            cmd.linear.x = vx*factor
            cmd.linear.y = vy*factor
            cmd.angular.z = wz*factor
        if reason != self._blocked:
            detail = self.motion.reason if reason == '横穿让行' else ''
            self.get_logger().info(f'[avoid] t={now:.2f} {reason or "恢复通行"} {detail}')
            self._blocked = reason
        self.pub.publish(cmd)

    def _on_cmd(self, msg):
        self._cmd = msg
        self._cmd_stamp = self.get_clock().now()

    # ---------- 几何 ----------
    def _min_in_sector(self, center: float) -> float:
        """返回 [center-sector, center+sector] 范围内最近的有效距离。"""
        scan = self._scan
        if scan is None or not scan.ranges:
            return float('inf')
        amin, inc = scan.angle_min, scan.angle_increment
        rmin, rmax = scan.range_min, scan.range_max
        best = float('inf')
        for i, r in enumerate(scan.ranges):
            if not math.isfinite(r) or r < rmin or r > rmax:
                continue
            if abs(_wrap(amin + i * inc - center)) <= self.sector:
                if r < best:
                    best = r
        return best

    def _clearance(self, front_range, back_range, left_range, right_range):
        # 雷达在机身前方 lidar_x 处，换算到四个边的净空
        front = front_range - (self.half_length - self.lidar_x)
        back = back_range - (self.half_length + self.lidar_x)
        left = left_range - self.half_width
        right = right_range - self.half_width
        return front, back, left, right

    # ---------- 主循环 ----------
    def _tick(self):
        cmd = Twist()
        now = self.get_clock().now()

        # 超时保护：上游（Nav2/键盘）挂了就停车
        if self._cmd_stamp is None or \
                (now - self._cmd_stamp).nanoseconds / 1e9 > self.cmd_timeout:
            cmd.linear.x = 0.0
            cmd.linear.y = 0.0
            cmd.angular.z = 0.0
            self._blocked = ''
            self.pub.publish(cmd)
            return

        vx = self._cmd.linear.x
        vy = self._cmd.linear.y
        wz = self._cmd.angular.z
        if self.predictive:
            self._guard(now.nanoseconds/1e9, max(-.6, min(.6, vx)),
                        max(-.4, min(.4, vy)), max(-1.2, min(1.2, wz)))
            return

        front_r = self._min_in_sector(0.0)
        back_r = self._min_in_sector(math.pi)
        left_r = self._min_in_sector(math.pi / 2.0)
        right_r = self._min_in_sector(-math.pi / 2.0)
        front, back, left, right = self._clearance(front_r, back_r, left_r, right_r)

        blocked = []
        if vx > 0.0 and front < self.front_margin:
            vx = 0.0
            blocked.append('前方%.2fm' % front)
        if vx < 0.0 and back < self.back_margin:
            vx = 0.0
            blocked.append('后方%.2fm' % back)
        if vy > 0.0 and left < self.side_margin:
            vy = 0.0
            blocked.append('左侧%.2fm' % left)
        if vy < 0.0 and right < self.side_margin:
            vy = 0.0
            blocked.append('右侧%.2fm' % right)

        if blocked:
            text = ','.join(blocked)
            if text != self._blocked:
                self.get_logger().warn('保险杠拦截：%s，已停止该方向' % text)
                self._blocked = text
        else:
            self._blocked = ''

        cmd.linear.x = max(-0.6, min(0.6, vx))
        cmd.linear.y = max(-0.4, min(0.4, vy))
        cmd.angular.z = max(-1.2, min(1.2, wz))
        self.pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = BumperGuard()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
