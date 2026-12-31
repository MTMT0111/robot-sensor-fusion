# Switchback test plan

This plan fixes the settings before inspecting the new recordings. It tests a rule selected on four previous drives against one new turning route. The original [screen](https://github.com/MTMT0111/robot-sensor-fusion/blob/f9f2790552b9f05f1fd7b424fe54919078b3b91a/robot_sensor_fusion/guard.py), [faults and scores](https://github.com/MTMT0111/robot-sensor-fusion/blob/f9f2790552b9f05f1fd7b424fe54919078b3b91a/tools/fault_study.py) and EKF are frozen at `f9f2790`.

## Inputs and pairing

- Use the first complete nine-stop Gazebo switchback capture for each of seeds 701, 702 and 703. Report any incomplete capture and retry separately. Preserve the sensor timestamps. Do not substitute other seeds or tune parameters to the observations.
- Drop gyro events in exactly one of (10, 20], (20, 30] or (30, 40] seconds from the first aligned wheel sample. Retain the whole wheel stream. Nine paired cases reuse three drives on one path.
- Generate two synthetic 1 Hz absolute headings from world yaw with independent zero-mean Gaussian noise (2° standard deviation), using the same Box–Muller draws as `tools.heading_study` and Python Random seeds 10000 + Gazebo seed for the primary and 20000 + Gazebo seed for the second channel. Draw from second one, reuse noise at equal timestamps, require exact wheel timestamps and inject no observations during the outage. Truth is available only for the initial pose, synthetic sensor generation and scoring.
- Keep the original clean, early and long fault definitions. The primary has no injected offset, or +75° on its first three or first five readings after the outage. The first reading arrives one second after the gap ends. There is no startup bias.

## Fixed methods

1. **imu_resume** uses wheels and retained gyro samples alone.
2. **compass** feeds raw post-gap primary headings to the EKF.
3. **confirmed** runs the original four-reading temporal gate. Calibrate the primary against unaided yaw at seconds 1–8. Use the original seven-reading history and 12° circular tolerance. Never revise earlier states.
4. **independent** adds a veto after confirmation. If the current raw primary and current second heading differ by more than 12° on the circle, withhold the primary update. Otherwise use the original confirmed, calibrated primary update. The second heading has independent noise and no burst. It never directly enters the EKF or changes the temporal gate's history.
5. **shared** uses the same veto and the same second-channel noise but applies the very same burst to both sensors. This negative control checks what happens when the two sources fail together.

The event lists use exact wheel timestamps and the same EKF configuration for all five methods. Neither the injected fault label nor future sensor observations are available to the decision rule.

## Outcomes

The main comparison is **independent versus confirmed under five faulty readings**. Report the median paired change in post-gap position RMSE (independent minus confirmed), the number of lower errors, and sustained recoveries for each method. Separately report whether the previous 0/12 sustained recoveries of the confirmed method recur on this route. Report all clean and three-error results, including regressions, plus the shared-burst control.

Use the original scores over all aligned timestamps strictly after the gap, including the wait for heading updates. Sustained recovery requires position error ≤0.50 m and wrapped yaw error ≤10° continuously through the last sample for at least two seconds. Blank times mean this criterion was never met. Report all 3 seeds × 3 windows × 3 fault settings × 5 methods = 135 rows, including final position error and rejection counts. These dependent windows provide a descriptive comparison only. No claim about real hardware or other routes follows from this test.
