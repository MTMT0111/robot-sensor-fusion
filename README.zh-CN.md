# 轮速与陀螺仪融合定位

[English](README.md) · [![Replay checks](https://github.com/MTMT0111/robot-sensor-fusion/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/robot-sensor-fusion/actions/workflows/checks.yml) · [仿真采集](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52580789175) · [算法实现](robot_sensor_fusion/core.py)

**转弯时陀螺仪断流 10 秒，会发生什么？** 同一条 Gazebo 环线上，纯轮速的位置均方根误差为 128.75 厘米，扩展卡尔曼滤波（EKF）融合后为 8.04 厘米。去掉第 10 到 20 秒的陀螺仪数据后，融合误差升至 145.84 厘米。

![陀螺仪完整时的路径与误差](docs/circuit.svg)

## 复现

使用 Python 3.10 及以上版本，运行时只依赖标准库。

```sh
git clone https://github.com/MTMT0111/robot-sensor-fusion.git
cd robot-sensor-fusion
python -m pip install .
robot-sensor-fusion examples/evaluation --svg circuit.svg
robot-sensor-fusion examples/evaluation --drop 10 20 --svg loss.svg
```

程序输出 JSON，包含区间覆盖率、位置和朝向误差、终点位姿及协方差。`--svg` 可省略，不能覆盖已有图。`--drop 10 20` 仅在回放时移除首个轮角时间戳之后第 (10, 20] 秒的读数，保留原文件。

![人为移除 10 秒信号，橙色表示回退到轮速估计的区间](docs/drop.svg)

断流后有 500 个区间改用轮速估计转向。恢复信号后，陀螺仪只能测量后续转角，无法补回先前丢失的绝对朝向。此时融合终点误差为 1.16 米，仍小于纯轮速的 2.50 米，但全程均方根误差更高。

## 恢复角速度后，怎样补回丢失的航向？

我在同一条环线上从第 21 秒起每秒增加一次**模拟罗盘**读数。全程位置均方根误差从 145.84 厘米降到 38.85 厘米。第一次航向修正后，位置误差短暂增大。滤波器通过协方差修正位置，罗盘本身无法测量位置。

![有无模拟罗盘时，断流后的航向和位置误差](docs/heading.svg)

四次行驶各回放三组断流窗口，分别从第 10、20、30 秒开始，持续 10 秒。两种方法同时恢复陀螺仪。实验组从断流结束后第 1 秒起，以 1 Hz 接收仿真参考航向叠加标准差 2° 的高斯噪声。该读数由程序生成，未使用实测罗盘。

断流后的位置均方根误差在 12 组配对中均下降，中位数从 1.029 米降至 0.287 米。统计包含等待首条航向读数的时间。终点误差在 10 组降低，另外两组折线在最早的断流窗口下反而升高。各窗口复用了同一行驶记录，以及同一时刻的噪声，不能当作 12 次独立采集。

```sh
python -m tools.heading_study --csv heading.csv
python -m tools.heading_plot --svg heading.svg
```

[逐组明细](docs/heading.csv) · [观测更新代码](robot_sensor_fusion/recovery.py) · [时间戳和角度测试](tests/test_recovery.py)

## 三条路线的平面位置均方根误差

单位为厘米。所有方法使用轮角计算行驶距离。直接积分用陀螺仪代替轮角计算转向。两列断流实验分别使用同一个 10 秒窗口。

| 路线 | 纯轮速 | 直接积分 | EKF | 断流后直接积分 | 断流后 EKF |
| --- | ---: | ---: | ---: | ---: | ---: |
| [绕柱](examples/calibration) | 18.81 | 7.19 | 6.93 | 106.09 | 104.87 |
| [环线](examples/evaluation) | 128.75 | 8.98 | 8.04 | 148.84 | 145.84 |
| [折线](examples/validation) | 69.50 | 11.81 | 10.96 | 22.36 | 22.08 |
| [折线复跑](examples/zigzag-repeat) | 68.81 | 12.14 | 11.35 | 18.64 | 18.27 |

四次完整回放的 EKF 位置均方根误差均较低。单看环线终点，直接积分的误差为 8.77 厘米，小于 EKF 的 10.53 厘米。[折线复跑](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52583407445)使用相同途经点和仿真种子，重启了仿真服务器。其余两条路线各跑一次，断流窗口只有一组，未做实车验证。

## 数据与算法

- [ROS 2 采集程序](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/d37fc5a3b59b7a147f62935e63839708d4092139/experiments/field_logs)共记录 17,101 对轮角与仿真世界位姿、68,599 条原始角速度。其中 68,388 条角速度落在轮角区间内。控制器使用仿真世界位姿，估计器只用第一个参考位姿初始化，其余参考值仅用于评分。
- 轮角约 50 Hz，陀螺仪约 200 Hz。对每个轮角区间 `(a,b]`，只使用截至 b 的该区间读数，按相邻时间戳的中点划分积分时长。读数不足两条或含边界在内的间隔超过 8 毫秒时回退到轮速。
- EKF 用轮速预测圆弧运动，将当前区间转角加入状态，再用陀螺仪积分值修正。更新后只保留位置、朝向及其 3×3 协方差。默认轮半径 33 毫米、轮距 160 毫米。噪声标准差是预设参数，未使用路线拟合。未显式建模零偏、倾斜、打滑相关性和通信延迟。

自带数据需放在同一目录，使用同一个时钟。`aligned.csv` 表头为 `t_ns,left_rad,right_rad,x_m,y_m,yaw_rad`，`imu.csv` 表头为 `t_ns,wz_rad_s`。时间用整数纳秒，长度用米，角度用弧度。轮角连续展开，前进为正。运行 `python -m unittest discover -s tests -v` 可复算全部八组实验。
