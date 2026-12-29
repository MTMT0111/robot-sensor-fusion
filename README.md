# Robot Sensor Fusion

[![Replay checks](https://github.com/MTMT0111/robot-sensor-fusion/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/robot-sensor-fusion/actions/workflows/checks.yml) · [中文说明](README.zh-CN.md) · [Capture run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52580789175) · [Estimator](robot_sensor_fusion/core.py)

**What happens when the gyro drops out during a turn?** Replay a TurtleBot3 circuit using the same wheel travel in three estimators. With continuous measurements, an extended Kalman filter (EKF) reduced position RMSE from **128.75 cm** with wheels alone to **8.04 cm**. Removing ten seconds of gyro data raised it to **145.84 cm**.

![Circuit with all 5,001 wheel intervals covered by simulated gyro readings](docs/circuit.svg)

## Try the outage

Python 3.10+ with no runtime dependencies. Install in a virtual environment.

```sh
git clone https://github.com/MTMT0111/robot-sensor-fusion.git
cd robot-sensor-fusion
python -m pip install .
robot-sensor-fusion examples/evaluation --svg circuit.svg
robot-sensor-fusion examples/evaluation --drop 10 20 --svg loss.svg
```

Both commands print JSON with measurement coverage, error metrics, final poses and covariance matrices. Use a fresh filename for each optional SVG. The second command omits readings with timestamps in **(10, 20] seconds** relative to the first wheel sample. It leaves the files intact.

![The same drive with 500 wheel intervals missing gyro updates, highlighted in amber](docs/drop.svg)

The filter falls back to wheels for 500 intervals. When gyro updates resume, they measure **new turns**. They cannot restore the absolute heading lost during the gap. The final XY error after the gap is 1.16 m, below the wheel-only 2.50 m, even though the error averaged over the full trajectory is worse.

## Can a heading observation repair the drift?

A gyro reports how fast the robot turns. What if we also get an absolute direction once a second? On the same circuit, adding a **simulated compass** from second 21 reduced full-drive XY RMSE from 145.84 to 38.85 cm. The first observation corrected yaw but increased position error briefly. An absolute heading does not directly measure position.

![Replay of a ten-second gyro outage with and without synthetic heading updates](docs/heading.svg)

The [paired experiment](tools/heading_study.py) removes one of three ten-second windows per replay, starting at 10, 20 or 30 s. Both methods regain gyro readings at the same time. The aided filter also receives reference yaw with Gaussian noise (2° standard deviation) once per second, starting one second after the gap. The added observations are synthetic. No compass was recorded in Gazebo.

| Across 4 drives × 3 outage windows | Gyro resumes | With compass |
| --- | ---: | ---: |
| Median post-outage XY RMSE | 1.029 m | 0.287 m |
| Median post-outage yaw RMSE | 0.432 rad | 0.054 rad |
| Median full-drive XY RMSE | 0.853 m | 0.240 m |

Post-outage scores include all timestamps strictly after the gap, including the wait for the first observation. XY RMSE after the gap fell in all 12 comparisons. Final position error fell in 10 and rose on both zigzags for the earliest outage. These replays share underlying trajectories and simulated noise at matching timestamps within each drive. They are paired comparisons, not 12 independent trials.

```sh
python -m tools.heading_study --csv heading.csv
python -m tools.heading_plot --svg heading.svg
```

[All 24 rows](docs/heading.csv) · [Estimator](robot_sensor_fusion/recovery.py) · [Timing and angle tests](tests/test_recovery.py)

For your own readings, pass a sequence of `Heading(t_ns, yaw_rad, std_rad)` to `recover(samples, imu, headings)`. Use the same yaw frame and clock as the poses. Each observation updates the first wheel endpoint at or after its timestamp. The defaults reject observations over 20 ms old and wrapped residuals above 2 radians. Position can change through covariance with heading.

## Three routes, four drives, identical parameters

XY RMSE in **centimetres**, including the initial pose. The first three drives come from [one Gazebo Classic run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52580789175). The last two columns use the same artificial outage on each drive.

| Drive | Wheels | Gyro turn | EKF | Gyro with loss | EKF with loss |
| --- | ---: | ---: | ---: | ---: | ---: |
| [Slalom](examples/calibration) · 50.60 s | 18.81 | 7.19 | 6.93 | 106.09 | 104.87 |
| [Circuit](examples/evaluation) · 100.02 s | 128.75 | 8.98 | 8.04 | 148.84 | 145.84 |
| [Zigzag](examples/validation) · 95.82 s | 69.50 | 11.81 | 10.96 | 22.36 | 22.08 |
| [Zigzag repeat](examples/zigzag-repeat) · 95.50 s | 68.81 | 12.14 | 11.35 | 18.64 | 18.27 |

The [second run](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52583407445) used the same zigzag waypoints and simulator seed in a fresh server. Its 4,776 wheel poses are scored independently of the first 4,792.

The EKF had the lowest full-data XY RMSE on all four captures. **Gyro integration gave a smaller circuit endpoint error** (8.77 cm versus 10.53 cm) and lower yaw RMSE. Two drives on one route and one outage window are insufficient to establish general reliability.

## Where the measurements go

1. The [ROS 2 recorder](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/d37fc5a3b59b7a147f62935e63839708d4092139/experiments/field_logs) logs unwrapped wheel angles and Gazebo world poses in `aligned.csv` at 50 Hz. The controller uses world odometry. The estimators use only the first reference pose, then score against later poses. `joints.csv`, `world.csv` and `summary.json` preserve the source streams and route metadata.
2. The IMU reports z-axis angular velocity at approximately 200 Hz. Of 68,599 raw readings, 68,388 fall in the wheel span of 17,101 paired poses across four drives. Each wheel interval `(a, b]` uses only readings through `b`. Each reading owns the time up to its midpoint with the next one. Edge readings extend to the interval boundaries.
3. **Wheels** uses differential wheel motion for yaw. **Gyro turn** substitutes the integrated rotation. **EKF** predicts motion along a constant-curvature arc, augments the state with that interval's turn and corrects it using the integrated gyro measurement. A Joseph covariance update preserves the shared pose and turn uncertainty. Only the pose and its 3 × 3 covariance carry forward.
4. Both gyro methods revert to wheel turns for intervals with fewer than two samples or any gap over 8 ms, including the edges. The default wheel gap limit is 100 ms. Invalid files, reversed time and attempts to overwrite a figure return status 2.

### Use your own capture

Supply two CSV files in one directory, sharing a clock. Use integer nanoseconds, radians and metres.

| File | Header |
| --- | --- |
| `aligned.csv` | `t_ns,left_rad,right_rad,x_m,y_m,yaw_rad` |
| `imu.csv` | `t_ns,wz_rad_s` |

Both wheel angles increase forward. Keep each wheel increment below π in magnitude. Use the axle midpoint as the reference. The model assumes a level platform, 33 mm wheel radii, 160 mm track width and independent errors. The assumed standard deviations are 0.02 m/s for wheel speed, 0.20 rad/s for wheel turn rate and 0.05 rad/s per gyro reading. These are fixed modeling assumptions. No route was used to calibrate them. Gyro bias, tilt, slip correlation and communication latency are outside this model.

See `robot-sensor-fusion --help` for overrides. Run `python -m unittest discover -s tests -v` to check the Jacobians, covariance, clock boundaries, reference isolation and [all eight replays](tests/test_captures.py). [Odom Drift Lab](https://github.com/MTMT0111/odom-drift-lab) explores the separate question of wheel geometry calibration.
