# Robot Sensor Fusion

[![Replay checks](https://github.com/MTMT0111/robot-sensor-fusion/actions/workflows/checks.yml/badge.svg)](https://github.com/MTMT0111/robot-sensor-fusion/actions/workflows/checks.yml) · [中文说明](README.zh-CN.md) · [Gazebo recordings](examples/switchback) · [Estimator](robot_sensor_fusion/core.py)

**Five wrong readings can agree with each other.** After ten seconds without a gyro, a wheel–IMU filter accepted the fourth and fifth incorrect headings on a new Gazebo route. A second synthetic heading caught both in all nine replays. When both channels shared the fault, the extra check caught neither.

**[Download the offline demo](https://github.com/MTMT0111/robot-sensor-fusion/raw/main/docs/switchback-player.zip)** · [135 results](docs/switchback.csv) · [Plan published before capture](https://github.com/MTMT0111/robot-sensor-fusion/blob/227a1f92b931c00a2f32400faff0b17f96fb68d9/docs/switchback-protocol.md) · [Decision rule](robot_sensor_fusion/crosscheck.py)

Extract and open `switchback.html`. At **+4 s**, switch the second heading from **Independent** to **Shared fault**. Watch the same primary reading go from vetoed to forwarded. The inspector covers the first 12 decisions and reports scores through the finish.

![Nine paired post-gap errors and all five methods under clean, three-error and five-error conditions](docs/switchback.svg)

## What changed on the new route

The earlier four-reading rule had **0/12** sustained recoveries under five consecutive +75° readings. This exact failure rate did not recur. On the switchback, the same rule recovered in **3/9**, all with the (20, 30] s outage. The independent veto reached **9/9**, and the shared-fault control stayed at **3/9**. Recovery requires position error ≤0.50 m and wrapped yaw error ≤10° through the finish for at least two seconds.

- **Error and delay.** The independent veto lowered post-gap position RMSE in 9/9 pairs. Medians were **0.886 → 0.146 m**. The median of the nine paired changes was **−0.383 m**. In seed 701 with a (10, 20] s outage, the estimate took **79.10 s** to enter the sustained interval.
- **Clean and shorter bursts.** With clean readings, raw heading fusion had lower error in 8/9 pairs than waiting for four readings (medians 0.110 and 0.126 m). With three wrong readings, confirmation alone recovered in 9/9 at a median 0.142 m. The peer veto changed no decisions in either condition.
- **Extra information.** Both simulated 1 Hz channels use world yaw plus independent 2° noise. After confirmation, the peer can veto a raw disagreement over 12°. Only the calibrated primary can update the EKF. These results assume a synchronous second source in the same frame.
- **Scope.** Each of three captures supplies three windows on one path. Seeds 701 and 703 have identical wheel and reference files. Their gyro recordings differ. Seed 703 includes two 9 ms gyro intervals and one wheel-only fallback before adding outages. [Timing and provenance](examples/switchback/README.md) explain why these replays cannot establish hardware reliability.

## Reproduce the comparison

Python 3.10+ with no runtime dependencies. Install in a virtual environment.

```sh
git clone https://github.com/MTMT0111/robot-sensor-fusion.git
cd robot-sensor-fusion
python -m pip install .
python -m tools.switchback --csv switchback.csv --svg switchback.svg
python -m tools.switchback_player switchback.html
python -m tools.fault_study --csv faults.csv --svg faults.svg
robot-sensor-fusion examples/evaluation --svg circuit.svg
robot-sensor-fusion examples/evaluation --drop 10 20 --svg loss.svg
```

Run from the checkout with fresh output paths. The [switchback replay](tools/switchback.py) prints grouped JSON and rebuilds the CSV and SVG. The inspector uses the committed CSV and recomputes event decisions. CI verifies both figures, both score tables and the unpacked HTML. The last two commands replay one drive with and without gyro readings in **(10, 20] seconds** relative to its first wheel timestamp.

## Earlier comparison on four drives

On four [earlier Gazebo drives](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/52580789175), corrupting the first three synthetic headings fooled an immediate consistency check. Waiting for four agreeing readings reduced median post-outage position RMSE from **0.960 m to 0.433 m**.

![Position RMSE across eight compass conditions and five methods, including early failures](docs/faults.svg)

[480 replay results](docs/faults.csv) · [Causal filter](robot_sensor_fusion/guard.py) · [Experiment](tools/fault_study.py) · [Tests](tests/test_fault_study.py)

### What recovery costs

The first three post-outage outliers increased the plain compass median from 0.287 to 0.780 m. The immediate gate accepted the bad cluster and withheld good readings. It performed worse than the plain compass in all 12 pairs. **Four-reading confirmation was designed after seeing this failure.** It improved 11 of 12 pairs against the plain compass. The slalom with the 10–20 s outage got worse (0.284 → 0.556 m). On noise alone the extra delay increased median error to 0.341 m. These are exploratory comparisons on reused data.

| Post-outage condition | Plain compass | Immediate gate | Four to confirm |
| --- | ---: | ---: | ---: |
| Noise only | 11/12 | 11/12 | 11/12 |
| Three bad readings at seconds 5–7 | 4/12 | 11/12 | 11/12 |
| Three bad readings at seconds 1–3 | 1/12 | 0/12 | 11/12 |
| Five bad readings at seconds 1–5 | 1/12 | 0/12 | 0/12 |
| New +15° bias after calibration | 0/12 | 0/12 | 0/12 |

Counts require **position error ≤0.50 m and absolute wrapped yaw error ≤10°** at every wheel sample for at least the last two seconds. These are illustrative tolerances. The CSV reports elapsed seconds from the end of gyro loss to the first two-second hold (`first_hold_s`) and to the hold that lasts through the finish (`recovery_s`). Empty times mean the criterion was never observed for long enough. All 12 plain-compass runs with outliers at 5–7 s briefly qualified, but only four finished within tolerance. A short drive leaves less time to recover.

A value of 0.02 s means the estimate already met the limits at the first wheel sample after the outage, before any compass update. This score cannot attribute recovery to a particular reading.

### How the comparison works

- **Inputs.** Each of four drives loses gyro readings in one of three ten-second windows. All five methods keep wheel odometry and resume gyro updates. The first two reproduce the [original paired study](docs/heading.csv) under noise alone. The remaining three additionally receive eight synthetic startup headings at seconds 1–8 for calibration only. This extra information matters.
- **Faults.** The simulator adds seeded 2° Gaussian noise to world yaw at 1 Hz. Fixed ±15° biases also affect startup. The late +15° shift affects only post-outage readings. Each burst adds +75° to consecutive observations, starting one or five seconds after the outage. The combined case adds both fixed +15° and the later burst. Matching timestamps share noise draws across methods, faults and windows. There are 4 × 3 × 8 × 5 rows from four captures. No physical compass was recorded.
- **Calibration.** At each exact wheel timestamp subtract unaided wheel/gyro yaw from measured yaw and wrap to the shortest angle. Use the startup circular medoid, the observed offset with the smallest sum of angular distances, as a fixed bias estimate. Startup assumes a known initial pose and reliable short-term inertial yaw. A bias appearing only after the outage can look like drift. The EKF keeps the original 2° measurement uncertainty and omits uncertainty shared through calibration.
- **Immediate gate.** The first post-gap offset seeds a fresh history. Compare each subsequent offset with the circular medoid of up to seven preceding offsets. Withhold jumps above 12°. Rejected offsets enter history too. A three-reading burst at seconds 5–7 was withheld in all 12 cases. A corrupt initial cluster can anchor the gate in the wrong direction.
- **Four to confirm.** Require four consecutive offsets all within 12° of each other before acquiring or replacing an anchor. Once acquired, use accepted history for the same check. Only the current confirmed reading reaches the EKF. Earlier poses stay unchanged. A persistent fault can satisfy consensus. The original 2-radian innovation gate still applies after both screens.

Use `robust_recover(samples, imu, calibration, headings, confirm=4)` from [guard.py](robot_sensor_fusion/guard.py) for your own exact-stamp readings. The default `confirm=1` selects the immediate gate. Both return an estimate and the screen decisions. The simulator and scorer use reference yaw. The estimators use the initial pose, then only sensor data up to each timestamp. [Isolation tests](tests/test_guard.py) change later truth and truncate future readings.

## Why absolute heading helps

On a TurtleBot3 circuit with continuous measurements, the extended Kalman filter (EKF) reduced position RMSE from **128.75 cm** with wheels alone to **8.04 cm**. Removing ten seconds of gyro data raised it to **145.84 cm**.

![Circuit with all 5,001 wheel intervals covered by simulated gyro readings](docs/circuit.svg)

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
