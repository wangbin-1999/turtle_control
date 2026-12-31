# 作业2.2：TurtleSim 开环 / 闭环轨迹控制

> 人形机器人实践课程 · 作业2.2
>
> 用 Python 写 ROS 节点控制小海龟走圆：先做**开环**（只发固定速度指令，不看位姿），
> 再做**闭环**（订阅 `/turtle1/pose`，实时算误差并修正），并在人为扰动下对比两者。

- 运行环境：Ubuntu 20.04（VirtualBox 虚拟机）+ ROS Noetic + turtlesim + Python 3.8
- 目标图形：圆心 `(5.544445, 6.544445)`、半径 `R = 1.0 m` 的圆，逆时针 2 圈（约 12.57 s）
- 所有实验数据均为虚拟机中实际运行 turtlesim 采集（`data/*.csv`），并非仿真估算

---

## 1. 目录结构

```
作业2.2/
├── README.md                      本文件（实现思路 + 结果 + 对比 + 思考）
├── scripts/
│   ├── open_loop_circle.py        开环控制：发布固定 (v, w) 让海龟走圆
│   ├── closed_loop_circle.py      闭环控制：订阅 /turtle1/pose，误差反馈走圆
│   ├── pose_recorder.py           位姿记录器（只记录 /turtle1/pose 到 CSV，用于评估）
│   └── analyze.py                 读取 CSV，计算径向误差指标、画对比图
├── data/
│   ├── open_loop_normal.csv       开环-正常 位姿记录
│   ├── closed_loop_normal.csv     闭环-正常 位姿记录
│   ├── open_loop_disturb.csv      开环-扰动 位姿记录
│   ├── closed_loop_disturb.csv    闭环-扰动 位姿记录
│   └── metrics.txt                analyze.py 输出的误差指标
└── screenshots/
    ├── open_loop_circle.png                    开环：走出的圆
    ├── closed_loop_circle.png                  闭环：走出的圆
    ├── open_loop_disturbance.png               开环遇扰动：偏离后画出另一个圆
    ├── closed_loop_disturbance_recovery.png    闭环遇扰动：自动回到目标圆
    ├── trajectory_comparison.png               开环/闭环 x-y 轨迹对比图
    ├── error_comparison.png                    径向误差对比图
    └── full/                                   虚拟机完整屏幕截图（含终端运行日志）
```

---

## 2. 目标轨迹的数学分析

turtlesim 的小海龟是差速驱动小车，运动学模型：

```
dx/dt = v·cos(θ)
dy/dt = v·sin(θ)
dθ/dt = w
```

若 `v`、`w` 保持恒定，则小海龟做匀速圆周运动：

- 半径：`R = v / w`
- 周期：`T = 2π / w`

取 **v = 1.0 m/s、w = 1.0 rad/s** → `R = 1.0 m`，`T = 2π ≈ 6.283 s`，走 2 圈需要 `2T ≈ 12.566 s`。
turtlesim 复位后小海龟位于 `(5.544445, 5.544445)`、朝向 `θ = 0`（+x 方向），逆时针转弯圆心在左侧 1 m 处，
即 **目标圆：圆心 (5.544445, 6.544445)、半径 1.0 m**。下面开环、闭环都以这个圆为参考。

---

## 3. 开环轨迹控制

### 3.1 实现思路

**开环 = 不测量、不反馈**：节点不订阅任何位姿，只按固定频率向 `/turtle1/cmd_vel` 发布同一个 `Twist`：

```python
cmd = Twist()
cmd.linear.x = 1.0      # 线速度 v (m/s)
cmd.angular.z = 1.0     # 角速度 w (rad/s)
start = rospy.Time.now()
while not rospy.is_shutdown():
    if (rospy.Time.now() - start).to_sec() >= duration:
        break
    pub.publish(cmd)    # 永远发同一组 (v, w)，不看海龟在哪
    rate.sleep()
```

走满设定时长（默认 2 圈 12.566 s）后连续发送 10 次零速度让海龟停下。
`scripts/open_loop_circle.py` 接受一个可选参数 `运行时长(秒)`。

### 3.2 运行结果

![开环轨迹：2 圈](screenshots/open_loop_circle.png)

终端日志（完整屏幕见 `screenshots/full/01_open_loop_normal_screen.png`）：

```
[INFO] 开环圆周运动开始：v=1.00 m/s, w=1.00 rad/s -> 半径 R=1.00 m, 周期 T=6.28 s, 时长 12.57 s
[INFO] 开环圆周运动结束（共运行 13.64 s）
```

无扰动时开环也走出了很规整的圆：对记录数据统计，2 圈内径向误差
**平均 0.0041 m、最大 0.0080 m、RMS 0.0050 m**（mm 级，来源是 turtlesim 离散步进积分与指令周期的微小偏差）。

> 但这不代表开环"可靠"——它只是恰好模型、初值、环境都完全符合预期。一旦有扰动，开环没有任何纠错能力（见第 5 节）。

---

## 4. 闭环轨迹控制

### 4.1 控制思路

**闭环 = 测量 + 反馈**：订阅 `/turtle1/pose`（turtlesim 以约 60 Hz 发布小海龟真实位姿 `(x, y, θ)`），
每个控制周期（20 Hz）计算误差并修正速度指令。

**① 误差定义**

设目标圆心 `(cx, cy) = (5.544445, 6.544445)`、半径 `R = 1.0 m`，当前位姿 `(x, y, θ)`：

```
ρ   = √((x−cx)² + (y−cy)²)        当前到圆心的距离
φ   = atan2(y−cy, x−cx)           当前相对圆心的方位角
e_r = ρ − R                        径向误差：>0 在圆外，<0 在圆内
θ_d = φ + π/2                      逆时针运动的切向期望航向
```

**② 由误差生成期望速度方向**

期望速度 = 切向速度 `v_d` + 径向修正 `v_r = −k_r·e_r`（在圆外就向内拉，在圆内就向外推）。
该向量相对切向偏转的角度为 `−atan2(v_r, v_d)`，所以期望航向：

```
θ_cmd = θ_d − atan2(v_r, v_d) = θ_d + atan2(k_r·e_r, v_d)
e_θ   = wrap(θ_cmd − θ)            航向误差，归一化到 (−π, π]
```

**③ 速度指令（前馈 + 比例反馈）**

```
w = v_d / R + k_θ · e_θ            前馈 ω_ff = v_d/R（沿圆匀速所需角速度）+ 航向比例反馈
v = v_d · cos(e_θ)                 航向偏差越大越减速；|e_θ| > 90° 时原地转向（v = 0）
```

再对 `v`、`w` 限幅：`v ∈ [0, 1.5] m/s`，`w ∈ [−2.0, 2.0] rad/s`。

**④ 参数**

| 参数 | 含义 | 取值 |
| --- | --- | --- |
| `v_d` | 期望切向线速度 | 1.0 m/s（与开环相同，保证对比公平） |
| `R` | 目标圆半径 | 1.0 m |
| `k_r` | 径向误差增益 | 1.5 (1/s) |
| `k_θ` | 航向误差增益 | 4.0 (1/s) |
| 输出限幅 | 线速度 / 角速度上限 | 1.5 m/s / 2.0 rad/s |
| 控制频率 | cmd_vel 发布频率 | 20 Hz |

结构框图：

```
                 θ_cmd, e_θ (反馈)                    /turtle1/pose
        ┌──────────────────────────────────────┐
        │                                      ▼
 目标圆参数 ──▶ 误差计算：e_r = ρ−R, e_θ = wrap(θ_cmd−θ) ──▶ 控制律：v=v_d·cos(e_θ), w=v_d/R+k_θ·e_θ
                                                                    │  /turtle1/cmd_vel
                                                                    ▼
                                                              ┌───────────┐
                                                              │ turtlesim │──▶ 小海龟 (x, y, θ)
                                                              └───────────┘
```

### 4.2 运行结果

![闭环轨迹：2 圈](screenshots/closed_loop_circle.png)

终端日志（每 1 s 打印一次误差，完整屏幕见 `screenshots/full/02_closed_loop_normal_screen.png`）：

```
[INFO] 闭环圆周控制开始：目标圆心 (5.544, 6.544)，半径 1.00 m，v_d=1.00 m/s，k_r=1.5，k_theta=4.0，时长 12.57 s
[INFO] t= 0.00s | 径向误差 e_r=+0.000 m | 航向误差 e_theta=+0.000 rad | v=1.00 m/s | w=+1.00 rad/s
[INFO] t= 1.05s | 径向误差 e_r=-0.005 m | 航向误差 e_theta=+0.000 rad | v=1.00 m/s | w=+1.00 rad/s
...
[INFO] t=12.05s | 径向误差 e_r=-0.005 m | 航向误差 e_theta=+0.001 rad | v=1.00 m/s | w=+1.00 rad/s
[INFO] 闭环圆周控制结束（共运行 13.10 s）
```

2 圈内径向误差 **平均 0.0041 m、最大 0.0047 m、RMS 0.0043 m**；稳态误差约 −0.005 m
（来自航向比例反馈的微小滞后），航向误差约 0.001 rad。

---

## 5. 开环 vs 闭环：对比实验

### 5.1 实验设计

为了看出两种控制方式的本质差异，在**同一目标圆、同一速度、同一初值**下做两组对比：

| 组别 | 实验 | 说明 |
| --- | --- | --- |
| A：正常 | 开环、闭环各走 2 圈 | 考验"模型准确时"的跟踪精度 |
| B：扰动 | 运行约 7 s（约 1.1 圈）时，用 `rosservice call /turtle1/teleport_absolute 7.8 5.0 1.2` 把海龟瞬移到圆外 | 模拟"被外力推走 / 定位突然跳变"的扰动，考察纠错能力 |

扰动点 `(7.8, 5.0, 1.2)` 在目标圆外约 1.7 m（`ρ ≈ 2.73 m`），朝向北偏东；两组都在扰动后继续运行到 16 s。
`pose_recorder.py` 全程只**记录** `/turtle1/pose`（不参与控制），CSV 由 `scripts/analyze.py` 计算径向误差并绘图。

### 5.2 轨迹截图

| 开环 | 闭环 |
| --- | --- |
| ![开环-扰动](screenshots/open_loop_disturbance.png) | ![闭环-扰动](screenshots/closed_loop_disturbance_recovery.png) |
| 被瞬移后仍按固定 (v, w) 跑，画出**另一个错位的圆**，回不到目标圆 | 被瞬移后位姿误差被立即检测到，转向并**自动回到目标圆**继续绕行 |

### 5.3 对比曲线

![轨迹对比](screenshots/trajectory_comparison.png)

![径向误差对比](screenshots/error_comparison.png)

### 5.4 定量指标（`data/metrics.txt`）

**A. 正常情况（无扰动，2 圈）**

| 指标 | 开环 | 闭环 |
| --- | --- | --- |
| 平均 \|e_r\| | 0.0041 m | 0.0041 m |
| 最大 \|e_r\| | 0.0080 m | **0.0047 m** |
| RMS | 0.0050 m | **0.0043 m** |

**B. 扰动情况（约 7 s 时瞬移到圆外 1.7 m）**

| 指标 | 开环 | 闭环 |
| --- | --- | --- |
| 扰动时刻（记录器时间） | 8.11 s | 7.98 s |
| 扰动后最大 \|e_r\| | 1.777 m | 1.730 m |
| 扰动后平均 \|e_r\| | 0.805 m | **0.200 m** |
| 恢复时间（回到 ±0.10 m 带内并保持 ≥ 1 s） | **未恢复** | **2.25 s** |
| 扰动后最长连续在 ±0.10 m 带内 | 0.24 s（只是穿过交点） | 10.27 s |
| 末段 3 s 平均 \|e_r\| | 0.2198 m | **0.0046 m** |

闭环扰动后的恢复过程（节点日志）：

```
t= 6.05s | e_r=-0.005 m | e_theta=+0.001 rad | v=1.00 m/s | w=+1.00 rad/s   ← 扰动前，稳定跟踪
t= 7.05s | e_r=+1.678 m | e_theta=+0.647 rad | v=0.80 m/s | w=+2.00 rad/s   ← 被瞬移，误差剧增，角速度饱和全力转向
t= 8.05s | e_r=+0.843 m | e_theta=-0.298 rad | v=0.96 m/s | w=-0.19 rad/s   ← 朝圆内切回
t= 9.05s | e_r=+0.124 m | e_theta=-0.278 rad | v=0.96 m/s | w=-0.11 rad/s
t=10.05s | e_r=-0.021 m | e_theta=-0.014 rad | v=1.00 m/s | w=+0.94 rad/s   ← 已回到目标圆附近
t=11.05s | e_r=+0.006 m | e_theta=+0.001 rad | v=1.00 m/s | w=+1.01 rad/s   ← 恢复稳态
t=12.05s | e_r=-0.004 m | e_theta=+0.001 rad | v=1.00 m/s | w=+1.00 rad/s
```

---

## 6. 思考与总结

1. **开环不是"走不准"，而是"错了不知道、也改不了"。**
   无扰动时开环同样能走出误差仅 8 mm 的圆——因为 turtlesim 是理想运动学模型、初值完全已知、指令周期稳定。
   但开环没有任何位姿信息，一旦初始航向有偏差、模型参数变化（如速度标定误差）或受到外力推挤，
   误差只会被"照单全收"地带着走：实验中瞬移后它继续按固定 (v, w) 绕**新的圆心**转，
   与目标圆的最大偏差 1.777 m，且永远不会回来。
2. **闭环的代价是"需要感知 + 需要整定"，换来的是抗扰与收敛。**
   闭环只多订阅了一个 `/turtle1/pose`，把"实际在哪"与"应该在哪"的偏差变成速度修正量；
   同样被瞬移 1.7 m 后，控制器立即检测到 `e_r = +1.678 m`，角速度给到上限 2 rad/s 尽快转回，
   2.25 s 回到 ±0.10 m 误差带，约 4 s 后恢复到 5 mm 的稳态误差。
3. **参数整定的直观理解。**
   - `k_θ` 决定"纠航向"的积极程度：太小收敛慢，太大容易超调/在目标附近来回摆；
   - `k_r` 决定"纠径向位置"的力度：它把期望航向相对切向偏转 `atan2(k_r·e_r, v_d)`，偏差越大转得越明显；
   - 前馈 `ω_ff = v_d/R` 让稳态时不需要靠误差"硬憋"出角速度，是稳态精度高的关键；
   - 限幅（`v≤1.5`、`w≤2.0`）避免扰动瞬间输出过大、轨迹剧烈抽搐。
4. **开环适合什么、闭环适合什么。**
   开环：任务短、环境确定、对成本/复杂度敏感（如固定节拍的流水线动作）；
   闭环：环境不确定、有扰动、要求精度和鲁棒性的场合（真实机器人几乎都用闭环）。
   实际机器人上，`/turtle1/pose` 这样的"真值位姿"并不免费——需要里程计/IMU/视觉定位，
   存在噪声、延迟与丢帧；闭环控制器必须能容忍这些不完美（可加滤波、积分项、速度前馈等）。
5. **本次实验的可改进点。**
   可继续比较不同形状（方形/S 形）、不同 `k` 参数下的收敛速度与超调；
   扰动方式除了瞬移还可以加"持续侧向推力"或"速度标定偏差"；
   闭环可加入积分项消除稳态 −0.005 m 的残余误差。

---

## 7. 复现步骤

环境：Ubuntu 20.04 + ROS Noetic（已 `source /opt/ros/noetic/setup.bash`），turtlesim 已安装；分析脚本需要 matplotlib。

```bash
# 终端 1：启动 ROS Master
roscore

# 终端 2：启动 turtlesim 仿真器
rosrun turtlesim turtlesim_node

# 终端 3：进入脚本目录（本仓库的 scripts/ 目录，或你存放脚本的目录）
cd scripts

# ---- 实验 A1：开环-正常（2 圈，12.566 s）----
rosservice call /reset
python3 pose_recorder.py data/open_loop_normal.csv &   # 记录位姿（仅评估用）
REC=$!
sleep 1
python3 open_loop_circle.py 12.566
sleep 0.5; kill -INT $REC

# ---- 实验 A2：闭环-正常 ----
rosservice call /reset
python3 pose_recorder.py data/closed_loop_normal.csv &
REC=$!
sleep 1
python3 closed_loop_circle.py 12.566
sleep 0.5; kill -INT $REC

# ---- 实验 B1：开环-扰动（7 s 时瞬移）----
rosservice call /reset
python3 pose_recorder.py data/open_loop_disturb.csv &
REC=$!
sleep 1
( sleep 7; rosservice call /turtle1/teleport_absolute 7.8 5.0 1.2 ) &
python3 open_loop_circle.py 16.0
sleep 0.5; kill -INT $REC

# ---- 实验 B2：闭环-扰动 ----
rosservice call /reset
python3 pose_recorder.py data/closed_loop_disturb.csv &
REC=$!
sleep 1
( sleep 7; rosservice call /turtle1/teleport_absolute 7.8 5.0 1.2 ) &
python3 closed_loop_circle.py 16.0
sleep 0.5; kill -INT $REC

# ---- 分析：生成指标与对比图 ----
python3 analyze.py --data-dir ../data --out-dir ../screenshots
```

> 说明：本仓库 `data/` 里的 CSV 是在虚拟机中通过共享目录直接记录到 `作业2.2/data/` 的；
> 上面示例里的路径按实际存放位置替换即可（`pose_recorder.py` 参数是 CSV 输出路径）。
> 实验截图 `screenshots/full/*.png` 为 VirtualBox 的 `VBoxManage controlvm rosnoetic screenshotpng` 抓取的完整屏幕，
> 其中的终端输出即运行日志；TurtleSim 窗口区域另裁剪放大为 `screenshots/*.png`。

---

## 8. 版本控制

本仓库使用 Git 管理，包含 `scripts/` 代码、`data/` 实验数据、`screenshots/` 截图与本说明文档。
提交记录见 `git log --stat`。
