## Notes on the differences (written by hand from the run of 2026-11-27T04:22Z, Hypha commit `e92bcf76a345`)

Not computed by `compare-ros.sh`: they read the tables above and a repeat of the run can change
the numbers and so these sentences. What was run outside the script is marked as such.

- **Real time: no difference outside the band.** For every variable the RMS difference between
  ROS 1 and Hypha is 0.70 to 0.86 of the larger of the two bands, and the largest difference is at
  most 1.13 times the larger band's largest (x 4.2e-3 m against 3.7e-3, vx 5.6e-2 m/s against
  5.1e-2, vy 5.6e-2 against 5.1e-2). The largest differences are about one sensor sigma (yaw 0.02 rad,
  speeds 0.05 m/s): an output at the update time lacks the messages that arrived after the update
  and stamped before it, and which those are differs from run to run. That reading fits the
  lockstep result, where every update has all of them and the two sides agree to 6e-7; it was
  not tested on its own. The full run (a different input) has no repeat; its differences between
  the two sides (x 9.3e-3 m, y 8.1e-3 m, yaw 3.7e-2 rad, vx 5.6e-2 m/s, vy 5.1e-2 m/s, wz 2.5e-2 rad/s)
  are of the size of the paced runs', x and y about twice theirs.
- **Lockstep: Hypha reproduces itself exactly, ROS 1 to rounding, and the two agree to the
  rounding of a time.**
  - Hypha against its repeat: all 12 variables equal bit for bit at all 900 updates.
  - ROS 1 against its repeat: at most 1.8e-14 (x), one unit in the last place from the second
    update on, 5 of 900 updates equal bit for bit. The stamps are equal. Unexplained. A
    guess, not tested: Eigen 3.3 (ROS 1) vectorises products by the alignment of the data, which
    changes between runs; the port is built with Eigen 5.0.
  - ROS 1 against Hypha: at most 5.7e-7 in x, 4.9e-7 in yaw, 3.6e-6 in the relative variance of
    x. This is the conversion of a time to a double. The filter takes its times as seconds in a
    double, at about 1.7e9 s one unit in the last place is 2.4e-7 s, and `ros::Time::toSec()` (the
    seconds plus 1e-9 times the nanoseconds) and `hypha::Time::seconds()` (the nanoseconds over
    1e9) differ by exactly that unit for 1457 of the 5500 stamps of the input and the update
    times (computed offline in Python); a velocity of 1.2 m/s over 2.4e-7 s is 3e-7 m. Outside the
    script, the lockstep run of the first 8 s of the input was repeated on both sides with the start
    value 166 666.665 s (one unit of the last place is 2.9e-11 s): over 240 updates ROS 1 and Hypha
    differ by at most 5.3e-15 in x, 2.8e-14 in y, 3.3e-16 in the quaternion, 1.1e-16 in the yaw rate,
    exactly 0 in vx and vy, and by at most 6e-16 relative in the variances. So the filter, the
    preparation of the measurements and the frames agree; the difference of 5.7e-7 comes from the
    clocks of the two frameworks, not from the port.
- **Against the trajectory: the same size on both sides.** In the paced runs the RMS error of the
  position is 2.7e-2 m on both sides (the largest 6.1e-2 and 6.0e-2 m), of the yaw 1.4e-2 rad, of the
  speed 2.3e-2 m/s and of the yaw rate 1.1e-2 rad/s; the lockstep runs of the two sides have the same
  values (position 2.70e-2 m, largest 6.00e-2 m), and the full run, with four times the samples, has
  smaller ones on both. The errors are those of the sensors, the rest is the filter's.
- **Latency is the update period.** The median of 16.3 to 18.1 ms is half of 33.3 ms on both sides: a
  measurement waits for the next update. The 99th percentile is 3 to 4 ms higher on the Hypha side
  (37.5 to 39.4 ms against 34.6 to 35.4 ms); the worst case, 43 to 49 ms, is not. The steps of the Hypha cycle start
  less regularly: the interval between the stamps of consecutive outputs has a standard deviation of
  3.9 to 4.4 ms (from 20 to 46 ms), the ROS 1 timer's 1.2 to 1.3 ms (from 24 to 42 ms), both with
  the same mean of 33.3 ms. That is the larger tail. The cause of the jitter is not known; it was
  not looked into (a guess: the wake-up of a host-time cycle in the Docker VM).
- **Performance.** The output rate is the `frequency`, 30.00 Hz, on both sides. The Hypha node uses
  1.7 to 1.8 % of a CPU against 4.9 % for ROS 1, and 4.4 % against 10.4 % at four times the
  rate; resident memory is 9.7 to 10.9 MB against 12.7 to 13.0 MB. Not explained; the numbers
  are the node process alone. The Hypha node reports no dropped sample, no rejected sample, no
  missed period and no overrun in all three real-time runs; ROS 1 reports nothing the probe can
  read, so its drops are not known. All ten runs were at a host load below 4.
- **The warnings of the Hypha log** are the two state changes of each input: "never arrived" in the
  first 500 ms (the node starts about a second before the probe sends) and "stale" after the
  last sample (the input ends). ROS 1 prints nothing.
- **An earlier run the same day (04:13Z) had a stall that did not come back.** The report of that
  run was replaced by this one. The Hypha paced run, started at a host load of 5.7, sent no output
  for 0.92 s at trajectory time 23.5 s and for about 1 s at 30.5 s, with 55 missed periods and 14
  odometry and 61 IMU samples dropped by the node (its own counters), while the probe sent on time; the
  longest step was 22 ms. The other real-time runs of that run had all their outputs, and four more Hypha paced runs
  outside the script at host loads of 2.5 to 3.4 had no gap over 0.1 s and no drop. Cause unknown; one event is not
  a result.
- **Hypha's clock driver loses what its first step sends (found by this comparison).** In the first
  lockstep runs the Hypha side differed from itself: at the first update the filter lacked the first
  IMU sample in 5 of 14 runs (the position at the first update 0.0350 m instead of 0.0411 m; ROS 1
  run on the input without that sample reproduces the first value to 3e-7). The first step of a clock
  driver is at the start value (`time.now` = start) and runs before the filter has joined, so what it
  sent was lost when the filter had not subscribed yet. With the same data shifted by 5 or by 10 ms,
  so that the first step sends nothing, 0 of 18 runs lost anything; with the first IMU sample
  removed, 0 of 8. The probe sends nothing in its first step now (the rows due go out in the
  second, with the same stamps); 8 of 8 short runs and both lockstep runs of this report are
  identical.
- **Not done.** The 3D variant (roll and pitch): both nodes support it, but the harness has one
  configuration per port, and a second one would be a larger change than this port needed. No
  measurement of dropped samples on the ROS 1 side.
