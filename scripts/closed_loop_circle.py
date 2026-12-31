#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
闭环轨迹控制：订阅 /turtle1/pose，实时计算误差并修正，让小海龟沿目标圆
（圆心 (5.544445, 6.544445)，半径 1.0 m）逆时针走 2 圈。

控制思路：
    1. 订阅 /turtle1/pose 得到当前位姿 (x, y, theta)；
    2. 计算相对圆心的极坐标：
           rho = sqrt((x - cx)^2 + (y - cy)^2)
           phi = atan2(y - cy, x - cx)
       径向误差（带符号，>0 在圆外、<0 在圆内）：
           e_r = rho - R
       逆时针运动的切向期望航向：
           theta_d = phi + pi/2
    3. 期望速度向量 = 切向速度 v_d  +  径向修正速度 v_r = -k_r * e_r
       其方向相对切向偏转  delta = -atan2(v_r, v_d)  （e_r>0 时向内偏，e_r<0 时向外偏），
       所以期望航向：
           theta_cmd = theta_d - atan2(v_r, v_d) = theta_d + atan2(k_r * e_r, v_d)
    4. 航向误差：e_theta = wrap(theta_cmd - theta)
       角速度采用「前馈 + 反馈」：
           w = w_ff + k_theta * e_theta ，  w_ff = v_d / R（沿圆匀速所需的角速度）
       线速度随航向误差自动调整、并限幅：
           v = v_d * cos(e_theta)，|e_theta| > 90° 时原地转向（v = 0）
    5. 以 20 Hz 发布 /turtle1/cmd_vel，直到运行时长结束。

用法：
    python3 closed_loop_circle.py [运行时长(秒)]
    不填时长时默认按 2 圈名义时间（约 12.566 s）运行。
"""

import math
import sys

import rospy
from geometry_msgs.msg import Twist
from turtlesim.msg import Pose

# ----------------- 目标圆参数（与开环一致） -----------------
CENTER_X = 5.544445         # 圆心 x (m)
CENTER_Y = 6.544445         # 圆心 y (m)
RADIUS = 1.0                # 半径 R (m)
V_DESIRED = 1.0             # 期望切向线速度 v_d (m/s)
LAPS = 2                    # 默认圈数

# ----------------- 闭环控制器参数 -----------------
K_RADIAL = 1.5              # 径向误差增益 k_r (1/s)
K_THETA = 4.0               # 航向误差增益 k_theta (1/s)
V_MAX = 1.5                 # 线速度上限 (m/s)
W_MAX = 2.0                 # 角速度上限 (rad/s)
CONTROL_RATE_HZ = 20.0      # 控制频率 (Hz)
REPORT_INTERVAL = 1.0       # 终端打印间隔 (s)


def wrap_angle(angle):
    """把角度归一化到 (-pi, pi]。"""
    return math.atan2(math.sin(angle), math.cos(angle))


class ClosedLoopCircleNode(object):
    def __init__(self):
        self.pose = None
        self.cmd_pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
        self.pose_sub = rospy.Subscriber('/turtle1/pose', Pose, self.on_pose)

    def on_pose(self, msg):
        self.pose = msg

    def compute_control(self):
        """根据当前位姿计算 (v, w, 径向误差, 航向误差)。"""
        x, y, theta = self.pose.x, self.pose.y, self.pose.theta

        dx, dy = x - CENTER_X, y - CENTER_Y
        rho = math.hypot(dx, dy)                # 当前到圆心的距离
        phi = math.atan2(dy, dx)                # 当前相对圆心的方位角

        e_r = rho - RADIUS                      # 径向误差：>0 在圆外，<0 在圆内
        theta_d = phi + math.pi / 2.0           # 逆时针切向的期望航向

        v_r = -K_RADIAL * e_r                   # 径向修正速度（在圆外时向圆心靠）
        theta_cmd = theta_d - math.atan2(v_r, V_DESIRED)

        e_theta = wrap_angle(theta_cmd - theta)  # 航向误差

        omega_ff = V_DESIRED / RADIUS           # 沿圆匀速运动所需角速度（前馈）
        w = omega_ff + K_THETA * e_theta        # 前馈 + 比例反馈
        w = max(-W_MAX, min(W_MAX, w))

        v = V_DESIRED * math.cos(e_theta)       # 航向偏差越大越慢
        if abs(e_theta) > math.pi / 2.0:
            v = 0.0                             # 偏差超过 90° 时先原地转向
        v = max(0.0, min(V_MAX, v))

        return v, w, e_r, e_theta

    def run(self, duration):
        rate = rospy.Rate(CONTROL_RATE_HZ)

        # 等待位姿数据与 cmd_vel 连接就绪
        deadline = rospy.Time.now() + rospy.Duration(5.0)
        while not rospy.is_shutdown() and rospy.Time.now() < deadline:
            if self.pose is not None and self.cmd_pub.get_num_connections() > 0:
                break
            rate.sleep()

        if self.pose is None:
            rospy.logerr("未收到 /turtle1/pose，请先启动 turtlesim_node")
            return

        rospy.loginfo("闭环圆周控制开始：目标圆心 (%.3f, %.3f)，半径 %.2f m，v_d=%.2f m/s，k_r=%.1f，k_theta=%.1f，时长 %.2f s"
                      % (CENTER_X, CENTER_Y, RADIUS, V_DESIRED, K_RADIAL, K_THETA, duration))

        start = rospy.Time.now()
        next_report = 0.0
        while not rospy.is_shutdown():
            elapsed = (rospy.Time.now() - start).to_sec()
            if elapsed >= duration:
                break

            v, w, e_r, e_theta = self.compute_control()

            cmd = Twist()
            cmd.linear.x = v
            cmd.angular.z = w
            self.cmd_pub.publish(cmd)

            if elapsed >= next_report:
                rospy.loginfo("t=%5.2fs | 径向误差 e_r=%+.3f m | 航向误差 e_theta=%+.3f rad | v=%.2f m/s | w=%+.2f rad/s"
                              % (elapsed, e_r, e_theta, v, w))
                next_report += REPORT_INTERVAL

            rate.sleep()

        # 停止
        stop = Twist()
        for _ in range(10):
            self.cmd_pub.publish(stop)
            rate.sleep()

        rospy.loginfo("闭环圆周控制结束（共运行 %.2f s）" % (rospy.Time.now() - start).to_sec())


def main():
    rospy.init_node('closed_loop_circle')
    duration = float(sys.argv[1]) if len(sys.argv) > 1 else LAPS * 2.0 * math.pi * RADIUS / V_DESIRED
    node = ClosedLoopCircleNode()
    try:
        node.run(duration)
    except rospy.ROSInterruptException:
        pass


if __name__ == '__main__':
    main()
