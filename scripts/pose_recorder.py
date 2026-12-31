#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
位姿记录器（仅用于实验评估，不参与控制）：
订阅 /turtle1/pose，把 (t, x, y, theta) 逐行写入 CSV，供 analyze.py 计算
径向误差并画开环/闭环对比图。

用法：
    python3 pose_recorder.py 输出文件.csv
    Ctrl+C 停止（会 flush 并关闭文件）。
"""

import csv
import sys

import rospy
from turtlesim.msg import Pose


def main():
    rospy.init_node('pose_recorder')

    out_path = sys.argv[1] if len(sys.argv) > 1 else 'pose_log.csv'
    f = open(out_path, 'w', newline='', encoding='utf-8')
    writer = csv.writer(f)
    writer.writerow(['t', 'x', 'y', 'theta'])
    f.flush()

    start = rospy.Time.now().to_sec()

    def callback(msg):
        t = rospy.Time.now().to_sec() - start
        writer.writerow(['%.4f' % t, '%.5f' % msg.x, '%.5f' % msg.y, '%.5f' % msg.theta])
        f.flush()

    def on_shutdown():
        try:
            f.flush()
            f.close()
        except Exception:
            pass

    rospy.Subscriber('/turtle1/pose', Pose, callback)
    rospy.on_shutdown(on_shutdown)
    rospy.loginfo('开始记录 /turtle1/pose -> %s' % out_path)
    rospy.spin()


if __name__ == '__main__':
    try:
        main()
    except rospy.ROSInterruptException:
        pass
