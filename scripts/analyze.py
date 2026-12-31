#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
开环 / 闭环轨迹对比分析：
  读取 data/ 下的 4 份位姿 CSV（正常开环、正常闭环、扰动开环、扰动闭环），
  计算径向误差指标，并生成对比图：
      screenshots/trajectory_comparison.png   正常 / 扰动 两种情况的 x-y 轨迹
      screenshots/error_comparison.png        径向误差随时间变化
  同时把指标打印出来并写入 data/metrics.txt。

用法：
    python3 analyze.py [--data-dir ../data] [--out-dir ../screenshots]
"""

import argparse
import csv
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

# 目标圆：圆心 (5.544445, 6.544445)，半径 1.0 m
CENTER_X = 5.544445
CENTER_Y = 6.544445
RADIUS = 1.0

TOL = 0.10                 # 认为回到轨迹的误差带 (m)
HOLD_TIME = 1.0            # 连续保持在误差带内的时间 (s)
DISTURB_THRESHOLD = 0.5    # 判定发生扰动的 |e_r| 阈值 (m)


def load_csv(path):
    ts, xs, ys = [], [], []
    with open(path, newline='', encoding='utf-8') as f:
        for row in csv.DictReader(f):
            try:
                ts.append(float(row['t']))
                xs.append(float(row['x']))
                ys.append(float(row['y']))
            except (KeyError, ValueError):
                continue
    return ts, xs, ys


def radial_error(x, y):
    return math.hypot(x - CENTER_X, y - CENTER_Y) - RADIUS


def normal_metrics(t, xs, ys):
    errs = [radial_error(x, y) for x, y in zip(xs, ys)]
    abs_e = [abs(e) for e in errs]
    return {
        'mean_abs': sum(abs_e) / len(abs_e),
        'max_abs': max(abs_e),
        'rms': math.sqrt(sum(e * e for e in errs) / len(errs)),
    }


def disturbed_metrics(t, xs, ys):
    errs = [radial_error(x, y) for x, y in zip(xs, ys)]
    n = len(t)

    # 扰动时刻 = |e_r| 第一次超过阈值的时刻
    idx = None
    for i, e in enumerate(errs):
        if abs(e) > DISTURB_THRESHOLD:
            idx = i
            break

    result = {'t_disturb': None, 'max_abs_post': None, 'mean_abs_post': None,
              'recovery': None, 'tail_mean_abs': None, 'tail_max_abs': None,
              'disturb_x': None, 'disturb_y': None}
    if idx is None:
        return result

    t_d = t[idx]
    result['t_disturb'] = t_d
    result['disturb_x'] = xs[idx]
    result['disturb_y'] = ys[idx]

    post_abs = [abs(e) for e in errs[idx:]]
    result['max_abs_post'] = max(post_abs)
    result['mean_abs_post'] = sum(post_abs) / len(post_abs)

    # 恢复时间：从扰动时刻起，第一次出现「连续 HOLD_TIME 秒 |e_r| <= TOL」
    rec = None
    i = idx
    while i < n:
        if abs(errs[i]) > TOL:
            i += 1
            continue
        j = i
        while j + 1 < n and abs(errs[j + 1]) <= TOL:
            j += 1
        if t[j] - t[i] >= HOLD_TIME:
            rec = t[i] - t_d
            break
        i = j + 1
    result['recovery'] = rec

    # 稳态误差：最后 3 秒
    tail_abs = [abs(e) for tt, e in zip(t, errs) if tt >= t[-1] - 3.0]
    result['tail_mean_abs'] = sum(tail_abs) / len(tail_abs)
    result['tail_max_abs'] = max(tail_abs)
    return result


def plot_trajectories(data, out_path):
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.8))

    circle_x = [CENTER_X + RADIUS * math.cos(a) for a in
                [2 * math.pi * k / 360 for k in range(361)]]
    circle_y = [CENTER_Y + RADIUS * math.sin(a) for a in
                [2 * math.pi * k / 360 for k in range(361)]]

    panels = [('normal', 'No disturbance: 2 laps'),
              ('disturb', 'With disturbance at t~7 s')]

    for ax, (key, title) in zip(axes, panels):
        ax.plot(circle_x, circle_y, '--', color='#2e7d32', lw=2.2, label='Desired circle (R=1.0 m)')
        if data.get('open_' + key) is not None:
            t, x, y = data['open_' + key]
            ax.plot(x, y, color='#d62728', lw=1.8, label='Open-loop')
        if data.get('closed_' + key) is not None:
            t, x, y = data['closed_' + key]
            ax.plot(x, y, color='#1f77b4', lw=1.8, label='Closed-loop')
        if key == 'disturb' and data.get('_disturb_point') is not None:
            dx, dy = data['_disturb_point']
            ax.plot([dx], [dy], marker='X', color='#ff9800', markersize=13,
                    markeredgecolor='k', linestyle='none', label='Disturbance (teleport)')
        ax.set_title(title, fontsize=13, fontweight='bold')
        ax.set_xlabel('x / m')
        ax.set_ylabel('y / m')
        ax.set_xlim(3.2, 9.2)
        ax.set_ylim(3.6, 8.8)
        ax.set_aspect('equal', adjustable='box')
        ax.grid(True, linestyle=':', alpha=0.6)
        ax.legend(loc='upper right', fontsize=9)

    fig.suptitle('TurtleSim trajectory: open-loop vs closed-loop', fontsize=15, fontweight='bold')
    fig.tight_layout(rect=(0, 0, 1, 0.94))
    fig.savefig(out_path, dpi=150, facecolor='white', bbox_inches='tight')
    plt.close(fig)


def plot_errors(data, out_path):
    fig, axes = plt.subplots(1, 2, figsize=(13, 5.2))

    # 左：正常情况
    ax = axes[0]
    if data.get('open_normal') is not None:
        t, x, y = data['open_normal']
        ax.plot(t, [abs(radial_error(a, b)) for a, b in zip(x, y)],
                color='#d62728', lw=1.8, label='Open-loop')
    if data.get('closed_normal') is not None:
        t, x, y = data['closed_normal']
        ax.plot(t, [abs(radial_error(a, b)) for a, b in zip(x, y)],
                color='#1f77b4', lw=1.8, label='Closed-loop')
    ax.set_title('No disturbance: |radial error|', fontsize=13, fontweight='bold')
    ax.set_xlabel('Time / s')
    ax.set_ylabel('|e_r| / m')
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend(loc='upper right', fontsize=9)

    # 右：有扰动
    ax = axes[1]
    if data.get('open_disturb') is not None:
        t, x, y = data['open_disturb']
        ax.plot(t, [abs(radial_error(a, b)) for a, b in zip(x, y)],
                color='#d62728', lw=1.8, label='Open-loop')
    if data.get('closed_disturb') is not None:
        t, x, y = data['closed_disturb']
        ax.plot(t, [abs(radial_error(a, b)) for a, b in zip(x, y)],
                color='#1f77b4', lw=1.8, label='Closed-loop')
    ax.axhspan(0, TOL, color='#2e7d32', alpha=0.10, label='Tolerance band (0.10 m)')
    if data.get('_disturb_time') is not None:
        ax.axvline(data['_disturb_time'], color='#ff9800', ls='--', lw=1.6,
                   label='Disturbance at t=%.2f s' % data['_disturb_time'])
    ax.set_title('With disturbance: |radial error|', fontsize=13, fontweight='bold')
    ax.set_xlabel('Time / s')
    ax.set_ylabel('|e_r| / m')
    ax.grid(True, linestyle=':', alpha=0.6)
    ax.legend(loc='upper right', fontsize=9)

    fig.suptitle('Radial error comparison: open-loop vs closed-loop', fontsize=15, fontweight='bold')
    fig.tight_layout(rect=(0, 0, 1, 0.93))
    fig.savefig(out_path, dpi=150, facecolor='white', bbox_inches='tight')
    plt.close(fig)


def main():
    here = os.path.dirname(os.path.abspath(__file__))
    parser = argparse.ArgumentParser()
    parser.add_argument('--data-dir', default=os.path.join(here, '..', 'data'))
    parser.add_argument('--out-dir', default=os.path.join(here, '..', 'screenshots'))
    args = parser.parse_args()

    files = {
        'open_normal': 'open_loop_normal.csv',
        'closed_normal': 'closed_loop_normal.csv',
        'open_disturb': 'open_loop_disturb.csv',
        'closed_disturb': 'closed_loop_disturb.csv',
    }

    data = {}
    for key, name in files.items():
        path = os.path.join(args.data_dir, name)
        if os.path.exists(path):
            data[key] = load_csv(path)
        else:
            print('[warn] missing:', path)

    os.makedirs(args.out_dir, exist_ok=True)

    lines = []
    lines.append('================ 开环 / 闭环 径向误差指标（相对目标圆 R=1.0 m） ================')
    lines.append('')
    lines.append('【正常情况（无扰动，2 圈）】')
    for label, key in [('开环 open-loop  ', 'open_normal'), ('闭环 closed-loop', 'closed_normal')]:
        if key in data:
            m = normal_metrics(*data[key])
            lines.append('  %s : 平均|e_r|=%.4f m, 最大|e_r|=%.4f m, RMS=%.4f m'
                         % (label, m['mean_abs'], m['max_abs'], m['rms']))

    lines.append('')
    lines.append('【扰动情况（t≈7 s 时将海龟瞬移到圆外 (7.8, 5.0, 1.2)）】')
    disturb_time = None
    disturb_point = None
    for label, key in [('开环 open-loop  ', 'open_disturb'), ('闭环 closed-loop', 'closed_disturb')]:
        if key in data:
            m = disturbed_metrics(*data[key])
            if disturb_time is None:
                disturb_time = m['t_disturb']
                disturb_point = (m['disturb_x'], m['disturb_y'])
            rec = m['recovery']
            rec_text = ('%.2f s' % rec) if rec is not None else '未恢复（开环没有反馈，偏差一直保留）'
            lines.append('  %s : 扰动时刻 t=%.2f s | 扰动后最大|e_r|=%.3f m | 扰动后平均|e_r|=%.3f m | 恢复时间=%s | 末段3s平均|e_r|=%.4f m | 末段3s最大|e_r|=%.4f m'
                         % (label, m['t_disturb'], m['max_abs_post'], m['mean_abs_post'], rec_text,
                            m['tail_mean_abs'], m['tail_max_abs']))

    text = '\n'.join(lines)
    print(text)
    with open(os.path.join(args.data_dir, 'metrics.txt'), 'w', encoding='utf-8') as f:
        f.write(text + '\n')

    data['_disturb_time'] = disturb_time
    data['_disturb_point'] = disturb_point

    plot_trajectories(data, os.path.join(args.out_dir, 'trajectory_comparison.png'))
    plot_errors(data, os.path.join(args.out_dir, 'error_comparison.png'))
    print('\n[saved] %s' % os.path.join(args.out_dir, 'trajectory_comparison.png'))
    print('[saved] %s' % os.path.join(args.out_dir, 'error_comparison.png'))


if __name__ == '__main__':
    main()
