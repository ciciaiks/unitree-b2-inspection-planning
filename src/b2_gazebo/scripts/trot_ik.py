#!/usr/bin/env python3
"""B2 足端轨迹 + 逆运动学步态（trot），力矩 PD 跟踪。

和正弦版本的本质区别：
  正弦版：直接让大腿/小腿角度按 sin 摆，足端轨迹不可控、支撑期也在滑。
  本版本：先规划**足端在世界中的轨迹**，再用解析逆运动学解出关节角，
         支撑相的足端锁在地面（相对机身以 -v 后退），摆动相抬腿前摆。
         这是真实四足机器人（包括 B2 主控）用的结构。

链路：
  /cmd_vel_safe → 步态相位机 → 每腿足端目标 (x_f, z_f)
                → 两连杆 IK → q_des[12]
                → PD：tau = Kp(q_des-q) - Kd*qd
                → /forward_effort_controller/commands（力矩）

机身高度/姿态仍由 b2_planar_stabilizer 保持（v1 折中：不做全身动力学）。

逆运动学（每条腿，矢状面内，两连杆各 0.35 m）：
  关节 origin 里烘了站姿（大腿 +0.9、小腿 -1.8），所以：
    a1 = 0.9 + q_thigh,  a2 = -0.9 + q_calf
    foot_x = -0.35(sin a1 + sin a2)
    foot_z = -0.35(cos a1 + cos a2)
  反解：
    S = atan2(-x, -z),  D = acos(clamp(hypot(x,z)/0.7, 0, 0.999))
    a1 = S + D,  a2 = S - D  →  q_thigh = a1 - 0.9,  q_calf = a2 + 0.9
"""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

JOINT_ORDER = [
    'FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint',
    'FR_hip_joint', 'FR_thigh_joint', 'FR_calf_joint',
    'RL_hip_joint', 'RL_thigh_joint', 'RL_calf_joint',
    'RR_hip_joint', 'RR_thigh_joint', 'RR_calf_joint',
]
LEGS = ['FL', 'FR', 'RL', 'RR']
# 各腿髋关节在机身系下的水平位置 (x, y)
HIP_XY = {'FL': (0.3285, 0.19), 'FR': (0.3285, -0.19),
          'RL': (-0.3285, 0.19), 'RR': (-0.3285, -0.19)}
BASE = {'FL': 0, 'FR': 3, 'RL': 6, 'RR': 9}
# 对角小跑：FL+RR 同相，FR+RL 反相
PHASE_OFFSET = {'FL': 0.0, 'RR': 0.0, 'FR': 0.5, 'RL': 0.5}

L1 = 0.35   # 大腿长
L2 = 0.35   # 小腿长


def leg_ik(x, z, L=None, baked=True):
    """足端位置（髋关节系，x 前 z 下）→ (q_thigh, q_calf)。"""
    L = L1 if L is None else L
    reach = math.hypot(x, z)
    reach = min(max(reach, 0.12), 0.66)
    # 方向角（从 -z 轴量起）
    s_ang = math.atan2(-x, -z)
    # 膝关节角
    cos_d = max(-1.0, min(1.0, reach / (2.0 * L)))
    d_ang = math.acos(cos_d)
    a1 = s_ang + d_ang
    a2 = s_ang - d_ang
    if baked:
        return a1 - 0.9, a2 + 0.9
    # URDF 里小腿关节是相对大腿的：世界角 a2 = q1 + q2
    return a1, a2 - a1


def leg_fk(q1, q2, L=None, baked=True):
    """关节角 → 足端位置（髋系，x 前 z 下）。"""
    if baked:
        a1 = 0.9 + q1
        a2 = -0.9 + q2
    else:
        a1 = q1
        a2 = q1 + q2     # 小腿世界角 = 大腿角 + 小腿相对角
    L = L1 if L is None else L
    return (-L * (math.sin(a1) + math.sin(a2)),
            -L * (math.cos(a1) + math.cos(a2)))


def _catmull_rom(p0, p1, p2, p3, t):
    """Catmull-Rom 样条：曲线穿过控制点，且一阶连续。"""
    return 0.5 * ((2.0 * p1)
                  + (-p0 + p2) * t
                  + (2.0 * p0 - 5.0 * p1 + 4.0 * p2 - p3) * t * t
                  + (-p0 + 3.0 * p1 - 3.0 * p2 + p3) * t * t * t)


# 摆动相抬腿曲线的关键点（归一化相位 0, .25, .5, .75, 1 上的高度系数）
# 参考四足步态规划里"起始点-关键点-最高点-关键点-结束点"的五点样条
_LIFT_KEYS = [0.0, 0.55, 1.0, 0.60, 0.0]


def swing_lift(s):
    """s∈[0,1] → 抬腿高度系数（0..1），经过 5 个关键点的平滑曲线。"""
    s = min(max(s, 0.0), 1.0)
    seg = min(int(s * 4.0), 3)
    t = s * 4.0 - seg
    i0 = max(seg - 1, 0)
    i1 = seg
    i2 = min(seg + 1, 4)
    i3 = min(seg + 2, 4)
    return _catmull_rom(_LIFT_KEYS[i0], _LIFT_KEYS[i1],
                        _LIFT_KEYS[i2], _LIFT_KEYS[i3], t)


class TrotIK(Node):
    def __init__(self):
        super().__init__('trot_ik')

        self.declare_parameter('rate', 100.0)
        self.declare_parameter('leg_len', 0.35)
        self.declare_parameter('baked_stance', True)   # 官方模型为 False   # 大腿/小腿长度（Go2=0.213）
        self.declare_parameter('stand_z', -0.60)      # 支撑相足端 z（压深抓地）
        self.declare_parameter('idle_z', -0.50)       # 待机足端 z（浅，减少漂移）
        self.declare_parameter('duty', 0.65)          # 支撑相占比
        self.declare_parameter('freq', 1.0)           # 步频 Hz
        self.declare_parameter('step_lift', 0.10)     # 抬腿高度 m
        self.declare_parameter('max_step', 0.18)      # 单步最大位移 m
        self.declare_parameter('v_max', 0.30)
        self.declare_parameter('turn_gain', 0.4)
        self.declare_parameter('kp_thigh', 80.0)
        self.declare_parameter('kp_calf', 80.0)
        self.declare_parameter('kp_hip', 40.0)
        self.declare_parameter('kd', 4.0)
        self.declare_parameter('ki', 30.0)   # 积分项：自动补上承重所需的恒定力矩
        self.declare_parameter('max_torque', 45.0)
        self.declare_parameter('mode', 'continuous')  # step | continuous
        # 腿部高度闭环：用足端目标 z 调机身高度（腿始终承重 -> 有摩擦）
        self.declare_parameter('height_target', 0.52)
        self.declare_parameter('height_kp', 0.0)   # 0 = 关闭腿部高度闭环（由插件锁高度）
        self.declare_parameter('height_kd', 0.5)
        self.declare_parameter('height_max', 0.08)
        self.declare_parameter('force_mode', False)   # True = 走 /leg_cmd 力控
        self.declare_parameter('speed_gain', 1.0)
        self.declare_parameter('prep_time', 0.4)
        self.declare_parameter('hip_roll_gain', 0.0)
        self.declare_parameter('stance_width', 0.0)
        self.declare_parameter('roll_trim', 0.0)
        self.declare_parameter('anchor_measured', True)
        self.declare_parameter('out_topic', '/joint_targets')
        self.declare_parameter('stride_scale', 1.0)   # 步幅标定系数
        self.declare_parameter('world_anchor', True)  # 支撑期按世界坐标锚定
        self.declare_parameter('fk_feedback', False)  # 默认关闭：支撑目标必须保持世界点不动，不能被反馈改写
        self.declare_parameter('fk_feedback_kp', 1.0)  # 运动学模式设为 False   # 足端高度配平（修正横滚）   # 髋外张角（加宽站姿）   # 髋关节横滚反馈增益
        self.declare_parameter('gait_pattern', 'trot')   # trot | crawl   # 起步前归位站姿的时长 s
        self.declare_parameter('body_mass', 74.0)
        self.declare_parameter('kp_z', 0.0)
        self.declare_parameter('kd_z', 0.0)
        self.declare_parameter('fz_sign', -1.0)
        self.declare_parameter('leg_share', 0.4)   # 腿承担的体重比例（其余由插件弹簧支撑）     # 力控速度标定（补偿足端打滑）
        self.declare_parameter('step_cycles', 1.0)
        self.declare_parameter('cmd_topic', '/cmd_vel_safe')
        self.declare_parameter('cmd_timeout', 0.6)
        self.declare_parameter('max_actual_speed', 0.35)
        self.declare_parameter('direction', -1.0)   # 实测该符号下才能推进

        g = self.get_parameter
        self.rate = float(g('rate').value)
        self.leg_len = float(g('leg_len').value)
        self.baked_stance = bool(g('baked_stance').value)
        self.stand_z = float(g('stand_z').value)
        self.idle_z = float(g('idle_z').value)
        self.duty = float(g('duty').value)
        self.freq = float(g('freq').value)
        self.step_lift = float(g('step_lift').value)
        self.max_step = float(g('max_step').value)
        self.v_max = float(g('v_max').value)
        self.turn_gain = float(g('turn_gain').value)
        self.kp_thigh = float(g('kp_thigh').value)
        self.kp_calf = float(g('kp_calf').value)
        self.kp_hip = float(g('kp_hip').value)
        self.kd = float(g('kd').value)
        self.ki = float(g('ki').value)
        self.max_torque = float(g('max_torque').value)
        self.mode = str(g('mode').value).lower()
        self.height_target = float(g('height_target').value)
        self.height_kp = float(g('height_kp').value)
        self.height_kd = float(g('height_kd').value)
        self.height_max = float(g('height_max').value)
        self.force_mode = bool(g('force_mode').value)
        self.speed_gain = float(g('speed_gain').value)
        self.prep_time = float(g('prep_time').value)
        self.hip_roll_gain = float(g('hip_roll_gain').value)
        self.stance_width = float(g('stance_width').value)
        self.roll_trim = float(g('roll_trim').value)
        self.anchor_measured = bool(g('anchor_measured').value)
        self.out_topic = str(g('out_topic').value)
        self.stride_scale = float(g('stride_scale').value)
        self.world_anchor = bool(g('world_anchor').value)
        self.fk_feedback = bool(g('fk_feedback').value)
        self.fk_kp = float(g('fk_feedback_kp').value)
        self._anchor_hits = 0
        self.dbg_fx = 0.0
        self.dbg_actx = 0.0
        self.dbg_ph = 0.0
        self._stance_ticks = 0
        self._last_report = 0
        self.gait_pattern = str(g('gait_pattern').value).lower()
        if self.gait_pattern == 'crawl':
            self.phase_offset = {'FL': 0.0, 'RR': 0.25, 'FR': 0.5, 'RL': 0.75}
            self.duty = max(self.duty, 0.75)
        else:
            self.phase_offset = dict(PHASE_OFFSET)
        self.body_mass = float(g('body_mass').value)
        self.kp_z = float(g('kp_z').value)
        self.kd_z = float(g('kd_z').value)
        self.fz_sign = float(g('fz_sign').value)
        self.leg_share = float(g('leg_share').value)
        self.step_cycles = float(g('step_cycles').value)
        self.cmd_timeout = float(g('cmd_timeout').value)
        self.max_actual_speed = float(g('max_actual_speed').value)
        self.direction = float(g('direction').value)

        self.phase = 0.0
        self.freq_eff = 0.6
        self._last_tick = None
        self.cycles_left = 0.0
        self.prev_active = False
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd = None
        self.actual_speed = 0.0
        self.q = [0.0] * 12
        self.qd = [0.0] * 12
        self.have_js = False
        self.bx = 0.0
        self.by = 0.0
        self.byaw = 0.0
        self.have_odom = False
        # 最近一次 /odom 的位姿与 twist：支撑目标要用它外推到 100 Hz
        self._odom_t = None
        self._odom_pose = None
        self._odom_vx = 0.0
        self._odom_vy = 0.0
        self._odom_wz = 0.0
        self.land_world = {leg: None for leg in LEGS}
        self.swing_world = {leg: None for leg in LEGS}
        self.land_x = {leg: 0.0 for leg in LEGS}
        self.have_land_x = {leg: False for leg in LEGS}
        self.body_z = 0.52
        self.roll = 0.0
        self.body_vz = 0.0
        # 以实测足端为基准的轨迹状态
        self.was_moving = False
        self.prep_left = 0.0
        self.gait_state = 'idle'
        self.prev_ph = {leg: 0.0 for leg in LEGS}
        self.last_fx = {leg: 0.0 for leg in LEGS}
        self.last_fz = {leg: -0.435 for leg in LEGS}
        self.ever_walked = False
        self.stance_x = {leg: 0.0 for leg in LEGS}
        self.swing_x0 = {leg: 0.0 for leg in LEGS}
        self.swing_z0 = {leg: -0.435 for leg in LEGS}
        self.swing_yo0 = {leg: 0.0 for leg in LEGS}
        self.last_yo = {leg: 0.0 for leg in LEGS}
        self.integral = [0.0] * 12

        self.pub = self.create_publisher(
            Float64MultiArray, self.out_topic, 10)
        self.leg_pub = self.create_publisher(
            Float64MultiArray, '/leg_cmd', 10)
        self.create_subscription(
            Twist, str(g('cmd_topic').value), self._on_cmd, 10)
        self.create_subscription(Odometry, '/odom', self._on_odom, 10)
        self.create_subscription(JointState, '/joint_states',
                                 self._on_joint_state, 10)
        # 不创建 ROS 定时器：本机 /clock 只有 10 Hz，仿真时间定时器会把 100 Hz 的
        # 步态更新拖成 10 Hz。改为在每个 /joint_states（100 Hz，带仿真时间戳）回调里
        # 推进一拍，目标以 100 Hz 发布，相位用消息时间戳推进。

        self.get_logger().info(
            'trot_ik: %.0fHz duty=%.2f freq=%.1f stand_z=%.3f lift=%.3f '
            'kp=(%.0f,%.0f) kd=%.1f'
            % (self.rate, self.duty, self.freq, self.stand_z, self.step_lift,
               self.kp_thigh, self.kp_calf, self.kd))

    # ---------- 回调 ----------
    def _on_cmd(self, msg):
        self.vx, self.vy, self.wz = msg.linear.x, msg.linear.y, msg.angular.z
        self.last_cmd = self.get_clock().now()

    def _on_odom(self, msg):
        tw = msg.twist.twist
        self.actual_speed = math.hypot(tw.linear.x, tw.linear.y)
        q = msg.pose.pose.orientation
        self.roll = math.atan2(2 * (q.w * q.x + q.y * q.z),
                               1 - 2 * (q.x * q.x + q.y * q.y))
        self.body_z = msg.pose.pose.position.z
        self.body_vz = tw.linear.z
        # 机身世界位姿（支撑相世界锚定用）
        p = msg.pose.pose.position
        self.bx, self.by = p.x, p.y
        siny = 2.0 * (q.w * q.z + q.x * q.y)
        cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        self.byaw = math.atan2(siny, cosy)
        self.have_odom = True
        self._odom_t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._odom_pose = (self.bx, self.by, self.byaw)
        self._odom_vx = tw.linear.x
        self._odom_vy = tw.linear.y
        self._odom_wz = tw.angular.z

    def _on_joint_state(self, msg):
        for i, name in enumerate(JOINT_ORDER):
            if name in msg.name:
                k = msg.name.index(name)
                if k < len(msg.position):
                    self.q[i] = msg.position[k]
                if k < len(msg.velocity):
                    self.qd[i] = msg.velocity[k]
        self.have_js = True
        stamp = msg.header.stamp
        sim_now = stamp.sec + stamp.nanosec * 1e-9
        if sim_now <= 0.0:
            sim_now = self.get_clock().now().nanoseconds / 1e9
        self._tick(sim_now)

    # ---------- 主循环 ----------
    def _tick(self, sim_now=None):
        stale = True
        if self.last_cmd is not None:
            cmd_age = (self.get_clock().now() - self.last_cmd).nanoseconds / 1e9
            stale = cmd_age > self.cmd_timeout

        # 相位步长用 /joint_states 的仿真时间戳，避免被 10 Hz 的 /clock 量化
        if sim_now is None:
            sim_now = self.get_clock().now().nanoseconds / 1e9
        if self._last_tick is None:
            dt = 1.0 / self.rate
        else:
            dt = min(max(sim_now - self._last_tick, 0.0), 0.1)
        self._last_tick = sim_now
        # /odom 只有 20 Hz；用最近一次位姿 + twist 外推到当前 /joint_states 时刻。
        # 否则支撑脚的目标相对位置会每 50 ms 跳一次，0.3 m/s 下就是 1.5 cm 的滑移。
        if self.have_odom and self._odom_pose is not None:
            odt = sim_now - self._odom_t
            if odt < 0.0:
                odt = 0.0
            x0, y0, yaw0 = self._odom_pose
            if odt <= 0.25:
                ym = yaw0 + 0.5 * self._odom_wz * odt
                vxw = math.cos(ym) * self._odom_vx - math.sin(ym) * self._odom_vy
                vyw = math.sin(ym) * self._odom_vx + math.cos(ym) * self._odom_vy
                self.bx = x0 + vxw * odt
                self.by = y0 + vyw * odt
                self.byaw = yaw0 + self._odom_wz * odt
            else:
                self.bx, self.by, self.byaw = x0, y0, yaw0

        vx = 0.0 if stale else self.vx
        speed = abs(vx) if not stale else 0.0
        activity = speed + (0.0 if stale else self.turn_gain * abs(self.wz))
        cmd_active = activity > 0.02

        # 点动：指令上升沿触发固定周期数
        if cmd_active and not self.prev_active:
            self.cycles_left = self.step_cycles
        self.prev_active = cmd_active

        if self.mode == 'step':
            moving = self.cycles_left > 0.0
        else:
            moving = cmd_active

        # 速度保护：实际速度远超指令就停止迈步（腿当刹车）
        if moving and self.actual_speed > max(1.0, abs(vx) * 3.0):
            moving = False

        # ---- 起步流程：先归位站姿 prep_time 秒，再开始迈步 ----
        # 用 gait_state 锁存，避免 prep 结束后又被重复触发
        if not cmd_active:
            self.gait_state = 'idle'
        elif self.gait_state == 'idle':
            self.gait_state = 'prep'
            self.prep_left = self.prep_time
            if not self.ever_walked:
                # 第一次起步：从站姿相位 0 开始
                self.phase = 0.0
                for leg in LEGS:
                    b0 = BASE[leg]
                    ax0, az0 = leg_fk(self.q[b0 + 1], self.q[b0 + 2],
                                      self.leg_len, self.baked_stance)
                    self.stance_x[leg] = ax0
                    self.swing_x0[leg] = ax0
                    self.swing_z0[leg] = az0
                    self.prev_ph[leg] = (self.phase + self.phase_offset[leg]) % 1.0
                self.get_logger().info('起步：归位站姿，然后开始迈步')
            else:
                # 暂停后恢复：保持相位和锚点，从暂停姿态继续下一步
                # （不重置 phase / prev_ph / anchor，否则会把腿拉回站姿）
                for leg in LEGS:
                    self.prev_ph[leg] = (self.phase + self.phase_offset[leg]) % 1.0
                self.get_logger().info('恢复：从暂停姿态继续（相位 %.2f）' % self.phase)

        now_ns = self.get_clock().now().nanoseconds
        if now_ns - self._last_report > 1e9:
            self._last_report = now_ns
            self.get_logger().info(
                'anchor hits=%d/%d' % (
                    self._anchor_hits, self._stance_ticks))
        if not hasattr(self, '_dbg_t') or now_ns - self._dbg_t > 1e9:
            self._dbg_t = self.get_clock().now().nanoseconds
            self.get_logger().info(
                'dbg vx=%.2f stale=%s active=%s state=%s phase=%.2f moving=%s off_FL=%.2f off_FR=%.2f f=%.2f odom=%s land=%s bx=%.2f'
                % (vx, stale, cmd_active, self.gait_state, self.phase, moving,
                   self.phase_offset['FL'], self.phase_offset['FR'], self.freq_eff,
                   self.have_odom, self.land_world['FL'] is not None, self.bx))

        if self.gait_state == 'walk':
            self.ever_walked = True

        if self.gait_state == 'prep':
            self.prep_left -= dt
            if self.prep_left <= 0.0:
                self.gait_state = 'walk'
                # 第一次起步：归位站姿已经完成，用此刻的实际足端位置建立锚点。
                # 这样第一段支撑不再落到"标称步幅"分支，也不会在刚落地时滑步。
                if not self.ever_walked and self.have_odom:
                    c = math.cos(self.byaw)
                    sn = math.sin(self.byaw)
                    for leg in LEGS:
                        b0 = BASE[leg]
                        ax0, az0 = leg_fk(self.q[b0 + 1], self.q[b0 + 2],
                                          self.leg_len, self.baked_stance)
                        hx, hy = HIP_XY[leg]
                        wx = self.bx + (hx + ax0) * c - hy * sn
                        wy = self.by + (hx + ax0) * sn + hy * c
                        self.land_world[leg] = (wx, wy)
                        self.swing_world[leg] = (wx, wy)
                        self.swing_x0[leg] = ax0
                        self.swing_yo0[leg] = 0.0
                        self.last_yo[leg] = 0.0
                        self.swing_z0[leg] = az0
                        self.land_x[leg] = wx
                        self.have_land_x[leg] = True
                elif self.have_odom:
                    # 暂停后恢复：仍在支撑相的腿用当前实测足端重新锚定，
                    # 避免恢复瞬间用暂停前的旧锚点把脚拉回去。
                    c = math.cos(self.byaw)
                    sn = math.sin(self.byaw)
                    for leg in LEGS:
                        ph0 = (self.phase + self.phase_offset[leg]) % 1.0
                        if ph0 >= self.duty:
                            continue          # 摆动中的腿继续原摆动轨迹
                        b0 = BASE[leg]
                        ax0, az0 = leg_fk(self.q[b0 + 1], self.q[b0 + 2],
                                          self.leg_len, self.baked_stance)
                        hx, hy = HIP_XY[leg]
                        wy_foot = hy + self.last_yo[leg]
                        wx = self.bx + (hx + ax0) * c - wy_foot * sn
                        wy = self.by + (hx + ax0) * sn + wy_foot * c
                        self.land_world[leg] = (wx, wy)
                        self.swing_x0[leg] = ax0
                        self.swing_yo0[leg] = self.last_yo[leg]
                        self.land_x[leg] = wx
                        self.have_land_x[leg] = True
            moving = False          # 归位期间不迈步，四腿压回标准站姿
        elif self.gait_state == 'walk':
            moving = True
        else:
            moving = False

        # ---- 自适应步频：让步幅始终等于 max_step，避免"频速不匹配 -> 滑步" ----
        v_abs = abs(vx)
        if max(v_abs, abs(self.wz) * 0.19 * 2.0) > 0.02:
            need = max(v_abs, abs(self.wz) * 0.19 * 2.0)
            f = self.duty * need / max(0.02, self.max_step)
            self.freq_eff = min(3.0, max(0.4, f))
        else:
            self.freq_eff = min(1.0, max(0.4, self.freq))

        if self.gait_state == 'walk':
            self.phase += self.freq_eff * dt
            if self.phase >= 1.0:
                self.phase -= 1.0
                if self.mode == 'step':
                    self.cycles_left -= 1.0
                    if self.cycles_left <= 0.0:
                        self.phase = 0.0

        # 单步位移：支撑期内足端相对机身以 -v 后退，步长 = v * T_stance
        # 转向时左右腿步长不同：机身以 wz 旋转，外侧腿要扫得更长
        t_stance = self.duty / self.freq_eff

        def leg_step(leg):
            y = 0.19 if leg in ('FL', 'RL') else -0.19
            s_i = (vx + self.wz * y) * t_stance * self.stride_scale
            return max(-self.max_step, min(self.max_step, s_i)) * self.direction

        def leg_step_y(leg):
            # 转弯时足端在机身系里的侧向步幅：dy = -wz * hip_x * T
            hx_l = HIP_XY[leg][0]
            return self.wz * hx_l * t_stance * self.stride_scale
        self.was_moving = moving

        # 腿部高度闭环：机身低了就把足端目标压深（腿伸得更长 -> 把机身顶起来）
        z_err = self.height_target - self.body_z
        z_adj = self.height_kp * z_err - self.height_kd * self.body_vz
        z_adj = max(-self.height_max, min(self.height_max, z_adj))
        stand_eff = self.stand_z - z_adj
        idle_eff = self.idle_z - z_adj

        # 每条腿的足端目标（以实测足端为基准，避免名义高度导致脚拖地）
        q_des = [0.0] * 12
        fx_leg = {l: 0.0 for l in LEGS}
        fz_leg = {l: 0.0 for l in LEGS}
        for leg in LEGS:
            b = BASE[leg]
            # 实测足端（髋系）
            act_x, act_z = leg_fk(self.q[b + 1], self.q[b + 2], self.leg_len, self.baked_stance)
            if leg == 'FL':
                self.dbg_actx = act_x
                self.dbg_ph = (self.phase + self.phase_offset[leg]) % 1.0
            ph = (self.phase + self.phase_offset[leg]) % 1.0
            pph = self.prev_ph[leg]

            if moving:
                # 相位跨越：支撑→摆动（记录抬腿基准），摆动→支撑（记录落脚点）
                if pph < self.duty <= ph:
                    self.swing_z0[leg] = act_z
                    # 摆动起点 = 支撑期最后一个目标点（世界坐标保持不变）。
                    # 不再使用"实测足端"，否则目标会先跳到实测点再前摆，看起来向后一蹭。
                    if (self.world_anchor and self.have_odom
                            and self.land_world[leg] is not None):
                        hx, hy = HIP_XY[leg]
                        c = math.cos(self.byaw)
                        sn = math.sin(self.byaw)
                        dx = self.land_world[leg][0] - self.bx
                        dy = self.land_world[leg][1] - self.by
                        fx_body = dx * c + dy * sn
                        fy_body = -dx * sn + dy * c
                        self.swing_x0[leg] = fx_body - hx
                        self.swing_yo0[leg] = fy_body - hy
                    else:
                        self.swing_x0[leg] = act_x
                        self.swing_yo0[leg] = -0.5 * leg_step_y(leg)
                if ph < pph:      # 相位回绕 = 进入支撑相（刚落地）
                    if self.have_odom:
                        hx, hy = HIP_XY[leg]
                        c = math.cos(self.byaw)
                        sn = math.sin(self.byaw)
                        self.land_x[leg] = self.bx + (hx + act_x) * c - hy * sn
                        self.have_land_x[leg] = True
                    # 落地点 = 摆动相最后一个目标点（世界坐标），保证"运动终点 =
                    # 下一刻起点"，而不是按当前机身位置重新算出一个偏移点。
                    sw = self.swing_world[leg]
                    if sw is not None:
                        self.land_world[leg] = sw
                    elif self.have_odom:
                        hx, hy = HIP_XY[leg]
                        fx_body = hx + leg_step(leg) * 0.5
                        c = math.cos(self.byaw)
                        sn = math.sin(self.byaw)
                        self.land_world[leg] = (
                            self.bx + fx_body * c - hy * sn,
                            self.by + fx_body * sn + hy * c)
                    # 用摆动相终点作为支撑相起点，保证轨迹连续
                    self.stance_x[leg] = self.swing_x0[leg] + leg_step(leg)
            self.prev_ph[leg] = ph

            # 横滚配平：低的一侧压得更深，把机身顶回来
            trim = 0.0
            if self.roll_trim != 0.0:
                sy = 1.0 if leg in ('FL', 'RL') else -1.0
                trim = sy * self.roll_trim * self.roll
                trim = max(-0.05, min(0.05, trim))

            yo = 0.0
            is_swing = False
            if not moving and self.ever_walked:
                # 停下后保持当前姿态（真实机器狗停下时不会把腿收回中立位）
                fx, fz = self.last_fx[leg], self.last_fz[leg]
                yo = self.last_yo[leg]
            elif not moving:
                fx, fz = 0.0, stand_eff - trim
                yo = 0.0
            elif ph < self.duty:
                # 支撑相：x/y 都用世界坐标锚定（只锚 x 时，转弯会因 y 不固定
                # 而让足端目标沿弧线漂移，看起来向后/侧滑）。
                s = ph / self.duty
                self._stance_ticks += 1
                wx = self.land_world[leg]
                # 任何情况下进入支撑都必须有锚点：若没有（例如中途启动），用当前
                # 实际足端位置作为锚点，绝不退回"标称步幅"让脚在地面上向后扫。
                if self.world_anchor and self.have_odom and wx is None:
                    hx, hy = HIP_XY[leg]
                    c = math.cos(self.byaw)
                    sn = math.sin(self.byaw)
                    self.land_world[leg] = (
                        self.bx + (hx + act_x) * c - hy * sn,
                        self.by + (hx + act_x) * sn + hy * c)
                    self.land_x[leg] = self.land_world[leg][0]
                    self.have_land_x[leg] = True
                    wx = self.land_world[leg]
                if self.world_anchor and self.have_odom and wx is not None:
                    dx = wx[0] - self.bx
                    dy = wx[1] - self.by
                    c = math.cos(self.byaw)
                    sn = math.sin(self.byaw)
                    hx, hy = HIP_XY[leg]
                    fx_body = dx * c + dy * sn
                    fy_body = -dx * sn + dy * c
                    fx = fx_body - hx
                    yo = fy_body - hy
                    # 限幅只防 odom 严重不同步把腿拉直。正常支撑期足端相对机身要从
                    # +S/2 扫到 -S/2，起步第一段支撑还要从 0 扫到 -S；原 0.75 倍限幅
                    # 会在多走一点（或起步第一段）时把锚点截断，导致脚在地上向后蹭。
                    lim = max(0.12, abs(leg_step(leg)) * 1.5)
                    if abs(fx) > lim:
                        fx = math.copysign(lim, fx)
                    self._anchor_hits += 1
                elif self.anchor_measured:
                    fx = self.stance_x[leg] - leg_step(leg) * s
                    yo = leg_step_y(leg) * (0.5 - s)
                else:
                    fx = leg_step(leg) * (0.5 - s)      # 标称：从 +step/2 退到 -step/2
                    yo = leg_step_y(leg) * (0.5 - s)
                fz = stand_eff - trim
            else:
                is_swing = True
                # 摆动相：
                #   x/y 用三次 Hermite（起落点速度为 0，落地不打滑、起步不甩）
                #   z 用平滑曲线（起落点垂直速度为 0，落地柔和）
                s = (ph - self.duty) / (1.0 - self.duty)
                S = leg_step(leg)
                hermit = 3.0 * s * s - 2.0 * s * s * s
                x_start = self.swing_x0[leg]   # 支撑末世界点，摆动从此点连续前摆
                fx = x_start + (S * 0.5 - x_start) * hermit
                fz = stand_eff + self.step_lift * swing_lift(s)
                gy = 0.5 * leg_step_y(leg)
                yo = self.swing_yo0[leg] + (gy - self.swing_yo0[leg]) * hermit
            if is_swing and self.have_odom:
                # 记录摆动目标的世界位置（x/y），落地时直接当成下一段支撑锚点
                hx, hy = HIP_XY[leg]
                c = math.cos(self.byaw)
                sn = math.sin(self.byaw)
                self.swing_world[leg] = (
                    self.bx + (hx + fx) * c - (hy + yo) * sn,
                    self.by + (hx + fx) * sn + (hy + yo) * c)

            # 闭环修正：用实测关节角反解出的足端世界 x，与落地点比较
            if (self.fk_feedback and moving and self.have_odom
                    and self.have_land_x[leg] and ph < self.duty):
                hx, hy = HIP_XY[leg]
                c = math.cos(self.byaw)
                sn = math.sin(self.byaw)
                foot_wx = self.bx + (hx + act_x) * c - hy * sn
                err = self.land_x[leg] - foot_wx
                fx = fx + max(-0.05, min(0.05, self.fk_kp * err))

            self.last_fx[leg] = fx
            self.last_fz[leg] = fz
            self.last_yo[leg] = yo
            fx_leg[leg] = fx
            if leg == 'FL':
                self.dbg_fx = fx
            fz_leg[leg] = fz
            q1, q2 = leg_ik(fx, fz, self.leg_len, self.baked_stance)
            b = BASE[leg]
            sgn = 1.0 if leg in ('FL', 'RL') else -1.0
            hip_cmd = sgn * self.stance_width
            if self.hip_roll_gain != 0.0:
                hip_cmd += sgn * self.hip_roll_gain * self.roll
            # 转弯侧向步：把 y 偏移换算成髋外摆角
            if abs(yo) > 1e-4:
                leg_v = max(0.2, -fz)
                hip_cmd += math.asin(max(-0.6, min(0.6, yo / leg_v)))
            hip_cmd = max(-0.6, min(0.6, hip_cmd))
            q_des[b + 0] = hip_cmd
            q_des[b + 1] = q1
            q_des[b + 2] = q2

        if self.force_mode:
            # 力控：支撑腿按足端向后速度出力，摆动腿给落点
            leg = Float64MultiArray()
            leg.data = [0.0] * 16
            for i, name in enumerate(LEGS):
                b = BASE[name]
                ph = (self.phase + self.phase_offset[name]) % 1.0
                st = 1.0 if (not moving or ph < self.duty) else 0.0
                leg.data[i * 4 + 0] = st
                if st > 0.5:
                    leg.data[i * 4 + 1] = -vx * self.speed_gain
                    # 竖直支撑力：重力 + 高度 PD（腿承重，脚才有法向力）
                    fz_tot = (self.leg_share * self.body_mass * 9.81
                              + self.kp_z * (self.height_target - self.body_z)
                              - self.kd_z * self.body_vz)
                    fz_tot = max(0.0, min(self.body_mass * 9.81 * 2.0, fz_tot))
                    leg.data[i * 4 + 2] = self.fz_sign * fz_tot / 4.0
                    leg.data[i * 4 + 3] = 0.0
                else:
                    leg.data[i * 4 + 1] = 0.0
                    leg.data[i * 4 + 2] = fx_leg[name]
                    leg.data[i * 4 + 3] = fz_leg[name]
            self.leg_pub.publish(leg)
            return

        # 位置模式：只发目标角度，PD 由插件在物理步里执行
        targets = Float64MultiArray()
        targets.data = q_des
        self.pub.publish(targets)


def main(args=None):
    rclpy.init(args=args)
    node = TrotIK()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
