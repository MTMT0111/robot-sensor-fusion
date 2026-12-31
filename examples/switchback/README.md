# Switchback recordings

These are the first complete nine-stop Gazebo captures from the [TurtleBot3 workflow](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/actions/runs/53016520951) at [87c384c](https://github.com/MTMT0111/ros2-turtlebot3-autonomous-robot/tree/87c384ceffef9f4ff4a4a0ffa3c8d6d4d834187f/experiments/field_logs). The [test plan](https://github.com/MTMT0111/robot-sensor-fusion/blob/227a1f92b931c00a2f32400faff0b17f96fb68d9/docs/switchback-protocol.md) predates acquisition. [source.json](source.json) records the revisions and SHA-256 hashes. Each directory contains the original paired wheel and world file, raw gyro, route summary and workflow stamp used here.

| Seed | Wheel pairs | Span | Raw gyro | Gyro in span | Max interval | Wheel-only intervals before injection |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| [701](701) | 5,240 | 104.78 s | 20,960 | 20,956 | 6 ms | 0 |
| [702](702) | 5,241 | 104.80 s | 20,968 | 20,960 | 6 ms | 0 |
| [703](703) | 5,240 | 104.78 s | 20,960 | 20,956 | 9 ms | 1 |

All three drives follow **one path**. Seeds 701 and 703 have byte-identical `aligned.csv` files and different `imu.csv` files. Every wheel interval lasts 20 ms. The gyro normally samples every 5 ms. Seed 703 has two 9 ms intervals ending 67.894 and 80.524 seconds after the first wheel stamp. The original integration rule checks intervals within each wheel bin, including distances to its edges. Only the bin ending at 67.90 s falls back to wheels. All timestamps remain intact. The artificial gyro outage removes exactly 2,000 samples per case, separately from that fallback.

## Rebuild

From the repository root, run `python -m tools.switchback --csv replay.csv --svg replay.svg`. The [replay](../../tools/switchback.py) verifies the four input files per seed before using them. The [tests](../../tests/test_switchback.py) also check the frozen estimator, protocol and source identifiers. The estimates use world pose only at startup. Later world yaw supplies a simulator for two synthetic heading sensors. World poses score the completed estimates.

- **Clock** — `drop_start_s` and `drop_end_s` are relative to the first wheel stamp. Remove gyro readings in (start, end]. `post_samples` counts wheel observations strictly after the end.
- **Fault** — `clean`, `early_burst` and `long_burst` change the first zero, three and five primary readings by +75°. The shared control applies that offset to the peer as well. The noise seeds stay fixed within a capture.
- **Counts** — `offered = withheld + accepted + gated`. The temporal screen and peer both contribute to `withheld`. Only the latter contributes to `vetoed`. `burst_withheld` counts all withheld readings with an injected offset. `gated` counts subsequent EKF rejections.
- **Scores** — `position_rmse_m` covers the full drive. `post_position_rmse_m` includes all post-gap samples, even while the gate waits. `first_hold_s` and `recovery_s` mark the start of the first qualifying two-second span and the one that lasts to the finish. Both use time since the end of the outage. Empty cells indicate no such span.

The [offline inspector](../../docs/switchback-player.zip) combines the [135 scores](../../docs/switchback.csv) with the first 12 decisions from each replay. Use `python -m tools.switchback_player replay.html` to rebuild it from the committed CSV and input files. Both commands require fresh output paths.
