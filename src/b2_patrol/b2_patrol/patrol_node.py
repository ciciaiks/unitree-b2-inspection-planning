#!/usr/bin/env python3
"""B2 四点自动巡检节点（ROS2 Humble / Nav2）

工作流程：
  1. 等待 Nav2 的 navigate_to_pose action server 上线；
  2. 按 waypoints.yaml 顺序下发 NavigateToPose 目标；
  3. 到达后执行"巡检动作"：原地自转一圈（模拟摄像头环视）+ 停留；
  4. 记录结果到 CSV，失败自动重试，超过重试次数则跳过并继续；
  5. 全部点位走完后按 loops 决定是否循环。

其它：
  - 发布 /inspection_status (std_msgs/String) 便于在 RViz 或终端观察；
  - 自转直接发布 /cmd_vel，此时 Nav2 目标已完成，不会冲突；
  - 旋转角度用 /odom 的 yaw 累积判断，不依赖定时器精度。

运行：
  ros2 run b2_patrol patrol_node --ros-args -p loops:=1
  ros2 launch b2_patrol patrol.launch.py
"""

import csv
import math
import os
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
import yaml
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from std_msgs.msg import Int32, String

# 状态机
WAIT_SERVER = 'WAIT_SERVER'
WAIT_RETRY = 'WAIT_RETRY'
NAVIGATING = 'NAVIGATING'
SPINNING = 'SPINNING'
DWELLING = 'DWELLING'
FINISHED = 'FINISHED'


def yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quaternion_from_yaw(yaw):
    return (0.0, 0.0, math.sin(yaw * 0.5), math.cos(yaw * 0.5))


def wrap_angle(angle):
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class PatrolNode(Node):
    def __init__(self):
        super().__init__('b2_patrol')

        default_wp = os.path.join(
            get_package_share_directory('b2_patrol'), 'config', 'waypoints.yaml')
        self.declare_parameter('waypoints_file', default_wp)
        self.declare_parameter('loops', 0)          # 0 = 无限循环
        self.declare_parameter('max_retries', 3)
        self.declare_parameter('startup_delay', 5.0)  # 看到 server 后再等这么久才发目标
        self.declare_parameter('retry_delay', 2.0)    # 失败后隔多久重试
        self.declare_parameter('spin_speed', 0.6)   # rad/s
        self.declare_parameter('spin_timeout', 40.0)  # s，自转超时保护
        self.declare_parameter('default_dwell', 2.0)
        self.declare_parameter('log_dir', os.path.expanduser('~/b2_patrol_logs'))
        self.declare_parameter('autostart', True)

        self.wp_file = self.get_parameter('waypoints_file').value
        self.max_loops = int(self.get_parameter('loops').value)
        self.max_retries = int(self.get_parameter('max_retries').value)
        self.startup_delay = float(self.get_parameter('startup_delay').value)
        self.retry_delay = float(self.get_parameter('retry_delay').value)
        self.spin_speed = float(self.get_parameter('spin_speed').value)
        self.spin_timeout = float(self.get_parameter('spin_timeout').value)
        self.default_dwell = float(self.get_parameter('default_dwell').value)
        self.log_dir = self.get_parameter('log_dir').value

        self.frame_id, self.waypoints = self._load_waypoints(self.wp_file)

        # ---- 接口 ----
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status_pub = self.create_publisher(String, '/inspection_status', 10)
        self.station_pub = self.create_publisher(Int32, '/inspection_station', 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')

        # ---- 运行状态 ----
        self.state = WAIT_SERVER
        self.idx = 0
        self.cycle = 0
        self.retries = 0
        self.ready_since = None      # 第一次看到 action server 的时刻
        self.retry_at = 0.0          # 下一次重试的时刻
        self.spin_accum = 0.0
        self.spin_last_yaw = None
        self.spin_started = 0.0
        self.t_dwell_start = 0.0
        self.t_station_start = 0.0
        self.cur_yaw = 0.0
        self.cur_pos = (0.0, 0.0)
        self._dwell_time = self.default_dwell
        self.rows = []
        self.log_path = os.path.join(
            self.log_dir, 'patrol_%s.csv' % datetime.now().strftime('%Y%m%d_%H%M%S'))

        os.makedirs(self.log_dir, exist_ok=True)
        self._init_csv()

        self.get_logger().info('巡检点位文件: %s（%d 个点位）'
                               % (self.wp_file, len(self.waypoints)))
        self.get_logger().info('循环圈数: %s，日志: %s'
                               % ('无限' if self.max_loops == 0 else self.max_loops,
                                  self.log_path))
        self.create_timer(0.1, self._tick)

    # ================= 数据加载 =================
    def _load_waypoints(self, path):
        with open(path, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f)
        frame_id = data.get('frame_id', 'map')
        waypoints = data.get('waypoints', [])
        if not waypoints:
            raise RuntimeError('%s 里没有 waypoints' % path)
        for wp in waypoints:
            wp.setdefault('yaw', 0.0)
            wp.setdefault('dwell', self.default_dwell)
            wp.setdefault('spin', True)
            wp.setdefault('name', 'wp_%.1f_%.1f' % (wp['x'], wp['y']))
        return frame_id, waypoints

    def _init_csv(self):
        with open(self.log_path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.writer(f)
            writer.writerow(['timestamp', 'cycle', 'station', 'result',
                             'duration_s', 'retries', 'x', 'y'])

    def _log_row(self, station, result, duration, retries):
        row = [datetime.now().strftime('%Y-%m-%d %H:%M:%S'), self.cycle,
               station, result, '%.2f' % duration, retries,
               '%.2f' % self.cur_pos[0], '%.2f' % self.cur_pos[1]]
        with open(self.log_path, 'a', newline='', encoding='utf-8') as f:
            csv.writer(f).writerow(row)
        self.rows.append(row)

    # ================= 回调 =================
    def _on_odom(self, msg):
        self.cur_yaw = yaw_from_quaternion(msg.pose.pose.orientation)
        self.cur_pos = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def _now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def _publish_status(self, text):
        self.status_pub.publish(String(data=text))
        self.get_logger().info(text)

    # ================= 状态机 =================
    def _tick(self):
        if self.state == WAIT_SERVER:
            if self.client.server_is_ready():
                # server 存在 ≠ 已激活：bt_navigator 在 configure 阶段就创建了 action
                # server，此时发目标会被直接拒绝。所以再多等 startup_delay 秒。
                if self.ready_since is None:
                    self.ready_since = self._now()
                    self.get_logger().info(
                        'action server 已出现，等待 %.1fs 让它完成激活'
                        % self.startup_delay)
                elif self._now() - self.ready_since >= self.startup_delay:
                    self.get_logger().info('开始巡检')
                    self._start_next_station()
            else:
                self.ready_since = None
                self.get_logger().info(
                    '等待 Nav2 action server ...', throttle_duration_sec=5.0)
        elif self.state == WAIT_RETRY:
            if self._now() >= self.retry_at:
                self.state = NAVIGATING
                self._send_goal(self.waypoints[self.idx])
        elif self.state == SPINNING:
            self._spin_tick()
        elif self.state == DWELLING:
            if self._now() - self.t_dwell_start >= self._dwell_time:
                self._finish_station('SUCCESS')

    def _start_next_station(self):
        # One start/end pair per station, independent of navigation retries.
        self.station_pub.publish(Int32(data=self.idx + 1))
        wp = self.waypoints[self.idx]
        self.state = NAVIGATING
        self.retries = 0
        self.t_station_start = self._now()
        self._send_goal(wp)

    def _send_goal(self, wp):
        goal = NavigateToPose.Goal()
        pose = PoseStamped()
        pose.header.frame_id = self.frame_id
        # 时钟还没跑（/clock 未到）时用 0 时间戳，tf2 会按"最新"处理，避免未来时间戳报错
        now = self.get_clock().now()
        pose.header.stamp = now.to_msg() if now.nanoseconds > 0 else Time().to_msg()
        pose.pose.position.x = float(wp['x'])
        pose.pose.position.y = float(wp['y'])
        qx, qy, qz, qw = quaternion_from_yaw(float(wp['yaw']))
        pose.pose.orientation.x = qx
        pose.pose.orientation.y = qy
        pose.pose.orientation.z = qz
        pose.pose.orientation.w = qw
        goal.pose = pose

        self._publish_status('[%d/%d] 巡检点 %s -> 导航中 (第 %d 次尝试)'
                             % (self.idx + 1, len(self.waypoints),
                                wp['name'], self.retries + 1))
        future = self.client.send_goal_async(goal, feedback_callback=self._on_feedback)
        future.add_done_callback(self._on_goal_accepted)

    def _on_feedback(self, feedback_msg):
        dist = feedback_msg.feedback.distance_remaining
        self.get_logger().debug('剩余距离 %.2f m' % dist)

    def _on_goal_accepted(self, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self._on_nav_failed('目标被拒绝')
            return
        handle.get_result_async().add_done_callback(self._on_nav_result)

    def _on_nav_result(self, future):
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self._start_inspection()
        elif status == GoalStatus.STATUS_CANCELED:
            self._on_nav_failed('导航被取消')
        else:
            self._on_nav_failed('导航失败 (status=%d)' % status)

    def _on_nav_failed(self, reason):
        wp = self.waypoints[self.idx]
        self.get_logger().warn('%s 失败: %s' % (wp['name'], reason))
        if self.retries < self.max_retries:
            self.retries += 1
            # 不要立刻重发：目标被拒绝往往是因为 Nav2 还没激活，
            # 隔 retry_delay 秒再试，给 bt_navigator 完成状态切换的时间。
            self.state = WAIT_RETRY
            self.retry_at = self._now() + self.retry_delay
            self.get_logger().info('%.1fs 后重试 %s (%d/%d)'
                                   % (self.retry_delay, wp['name'],
                                      self.retries, self.max_retries))
            return
        self._finish_station('FAILED')

    # ================= 巡检动作 =================
    def _start_inspection(self):
        wp = self.waypoints[self.idx]
        self._publish_status('[%d/%d] 到达 %s，开始巡检'
                             % (self.idx + 1, len(self.waypoints), wp['name']))
        self._dwell_time = float(wp['dwell'])
        if bool(wp['spin']):
            self.state = SPINNING
            self.spin_accum = 0.0
            self.spin_last_yaw = self.cur_yaw
            self.spin_started = self._now()
        else:
            self.state = DWELLING
            self.t_dwell_start = self._now()

    def _spin_tick(self):
        # 累积 yaw 增量
        delta = wrap_angle(self.cur_yaw - self.spin_last_yaw)
        self.spin_last_yaw = self.cur_yaw
        self.spin_accum += abs(delta)

        elapsed = self._now() - self.spin_started
        if self.spin_accum >= 2.0 * math.pi or elapsed >= self.spin_timeout:
            self._stop_robot()
            self.get_logger().info('环视完成 (%.1f°)' % math.degrees(self.spin_accum))
            self.state = DWELLING
            self.t_dwell_start = self._now()
            return

        twist = Twist()
        twist.angular.z = self.spin_speed
        self.cmd_pub.publish(twist)

    def _stop_robot(self):
        self.cmd_pub.publish(Twist())

    def _finish_station(self, result):
        self.station_pub.publish(Int32(data=-(self.idx + 1)))
        wp = self.waypoints[self.idx]
        duration = self._now() - self.t_station_start
        self._log_row(wp['name'], result, duration, self.retries)
        self._publish_status('[%d/%d] %s 完成: %s，用时 %.1fs'
                             % (self.idx + 1, len(self.waypoints),
                                wp['name'], result, duration))

        self.idx += 1
        if self.idx < len(self.waypoints):
            self._start_next_station()
            return

        # 一圈结束
        self.cycle += 1
        self.idx = 0
        if self.max_loops != 0 and self.cycle >= self.max_loops:
            self._finish_patrol()
        else:
            self._publish_status('第 %d 圈巡检完成，开始下一圈' % self.cycle)
            self._start_next_station()

    def _finish_patrol(self):
        self.state = FINISHED
        self._stop_robot()
        ok = sum(1 for r in self.rows if r[3] == 'SUCCESS')
        total = len(self.rows)
        self._publish_status('巡检结束：成功 %d / %d，日志 %s'
                             % (ok, total, self.log_path))
        for r in self.rows:
            self.get_logger().info('  %s | %s | %s | %ss' % (r[1], r[2], r[3], r[4]))

    def destroy_node(self):
        try:
            self._stop_robot()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
