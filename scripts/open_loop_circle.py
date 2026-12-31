#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
开环轨迹控制：让 turtlesim 的小海龟走一个圆（半径 1 m，默认 2 圈）。

原理（开环）：
    turtlesim 中差速小车的运动学模型为
        dx/dt = v * cos(theta)
        dy/dt = v * sin(theta)
        dtheta/dt = w
    只要线速度 v 与角速度 w 保持恒定，小海龟就走一个圆：
        半径 R = v / w
        周期 T = 2*pi / w
    取 v = 1.0 m/s、w = 1.0 rad/s，得到 R = 1.0 m、T = 2*pi ≈ 6.283 s。
    小海龟从 (5.544445, 5.544445, 0) 出发，逆时针走出圆心为
    (5.544445, 6.544445)、半径 1.0 m 的圆。

    本节点只按固定频率发布固定的 /turtle1/cmd_vel，不订阅位姿、不做任何
    修正，因此是典型的开环控制：轨迹是否准确完全取决于模型和初始状态。

用法：
    python3 open_loop_circle.py [运行时长(秒)]
    不填时长时默认走 2 圈（约 12.566 s）。
"""

import math
import sys

import rospy
from geometry_msgs.msg import Twist

# ----------------- 开环控制参数 -----------------
LINEAR_SPEED = 1.0          # 线速度 v (m/s)
ANGULAR_SPEED = 1.0         # 角速度 w (rad/s)
LAPS = 2                    # 默认圈数
PUBLISH_RATE = 10.0         # cmd_vel 发布频率 (Hz)


def main():
    rospy.init_node('open_loop_circle')

    duration = float(sys.argv[1]) if len(sys.argv) > 1 else LAPS * 2.0 * math.pi / ANGULAR_SPEED
    radius = LINEAR_SPEED / ANGULAR_SPEED
    period = 2.0 * math.pi / ANGULAR_SPEED

    pub = rospy.Publisher('/turtle1/cmd_vel', Twist, queue_size=10)
    rate = rospy.Rate(PUBLISH_RATE)

    # 等待 turtlesim 订阅到 /turtle1/cmd_vel，避免开头几条指令丢失
    deadline = rospy.Time.now() + rospy.Duration(3.0)
    while pub.get_num_connections() == 0 and not rospy.is_shutdown() and rospy.Time.now() < deadline:
        rospy.sleep(0.05)

    rospy.loginfo("开环圆周运动开始：v=%.2f m/s, w=%.2f rad/s -> 半径 R=%.2f m, 周期 T=%.2f s, 时长 %.2f s"
                  % (LINEAR_SPEED, ANGULAR_SPEED, radius, period, duration))

    cmd = Twist()
    cmd.linear.x = LINEAR_SPEED
    cmd.angular.z = ANGULAR_SPEED

    start = rospy.Time.now()
    while not rospy.is_shutdown():
        elapsed = (rospy.Time.now() - start).to_sec()
        if elapsed >= duration:
            break
        pub.publish(cmd)            # 永远发布同一组 (v, w)，不看小海龟在哪里
        rate.sleep()

    # 停止：连续发送零速度，让海龟停下
    stop = Twist()
    for _ in range(10):
        pub.publish(stop)
        rate.sleep()

    rospy.loginfo("开环圆周运动结束（共运行 %.2f s）" % (rospy.Time.now() - start).to_sec())


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
