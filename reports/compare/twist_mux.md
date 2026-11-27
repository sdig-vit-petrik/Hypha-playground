# Compare with ROS 1: twist_mux

**Preliminary: host under load.** The 1 minute load average of the host at the start of each run was: ROS 1 paced 4.04, ROS 1 paced-repeat 3.23, ROS 1 full 3.26, Hypha paced 3.78, Hypha paced-repeat 4.07, Hypha full 3 (a final measurement needs every run below 4). Read the timing and CPU numbers as an order of magnitude, not as a result.

Run on 2026-11-27T03:32:38Z. Load average (1, 5, 15 minutes) of the Docker VM when each container started: ROS 1 paced 0.17 0.07 0.02, ROS 1 paced-repeat 0.17 0.10 0.03, ROS 1 full 0.22 0.14 0.05, Hypha paced 0.31 0.12 0.04, Hypha paced-repeat 0.27 0.14 0.05, Hypha full 0.12 0.12 0.05.

## Setup

|  | ROS 1 | Hypha |
|---|---|---|
| node | released package `ros-noetic-twist-mux 3.1.3-1focal.20250520.044358` (`ros:noetic`, Ubuntu 20.04) | the port, built from source against the SDK of commit `e92bcf76a345` |
| image | `sha256:e7d360c7ce8e` | `ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64` (Ubuntu 26.04) |
| command | `/repo/compare/ros/params-node.sh /opt/ros/noetic/lib/twist_mux/twist_mux __name:=twist_mux _topics:=[{"name":"navigation","topic":"/nav_vel","timeout":0.5,"priority":10},{"name":"joystick","topic":"/joy_vel","timeout":0.5,"priority":100},{"name":"keyboard","topic":"/key_vel","timeout":0.5,"priority":90},{"name":"tablet","topic":"/tab_vel","timeout":0.5,"priority":100}] _locks:=[{"name":"pause","topic":"/pause_navigation","timeout":0.5,"priority":100},{"name":"loop_closure","topic":"/stop_closing_loop","timeout":0.0,"priority":200},{"name":"joystick_lock","topic":"/joy_priority","timeout":0.0,"priority":100}] ` | `/sdk/e92bcf76a34509c4d28bed323777af2339747cfe/playground/build/twist_mux/twist_mux /repo/ports/twist_mux/../../compare/twist_mux/twist_mux.toml` |

Host: Darwin 27.2.0 arm64. Docker: Docker Desktop, 10 CPUs, 8214851584 bytes, aarch64. The node runs on VM CPUs 2,3, the probe (and `roscore` on the ROS 1 side) on 4,5; each container may use both sets. Input: 30 s of the same script of events (seed 1), the same file for both sides: the fastest velocity input sends at 50 Hz (the paced runs, the second one a repeat) and at 400 Hz (the full run); the others send at a fraction.

### Parameter mapping

| ROS 1 parameter | value | TOML key of the port | value |
|---|---|---|---|
| topics[navigation].topic | `/nav_vel` | `ports.inputs.navigation.topic` | `/nav_vel` |
| topics[navigation].timeout | `0.5` | `ports.inputs.navigation.silence_ms` | `500` |
| topics[navigation].priority | `10` | `ports.inputs.navigation.priority` | `10` |
| topics[joystick].topic | `/joy_vel` | `ports.inputs.joystick.topic` | `/joy_vel` |
| topics[joystick].timeout | `0.5` | `ports.inputs.joystick.silence_ms` | `500` |
| topics[joystick].priority | `100` | `ports.inputs.joystick.priority` | `100` |
| topics[keyboard].topic | `/key_vel` | `ports.inputs.keyboard.topic` | `/key_vel` |
| topics[keyboard].timeout | `0.5` | `ports.inputs.keyboard.silence_ms` | `500` |
| topics[keyboard].priority | `90` | `ports.inputs.keyboard.priority` | `90` |
| topics[tablet].topic | `/tab_vel` | `ports.inputs.tablet.topic` | `/tab_vel` |
| topics[tablet].timeout | `0.5` | `ports.inputs.tablet.silence_ms` | `500` |
| topics[tablet].priority | `100` | `ports.inputs.tablet.priority` | `100` |
| locks[pause].topic | `/pause_navigation` | `ports.inputs.pause.topic` | `/pause_navigation` |
| locks[pause].timeout | `0.5` | `ports.inputs.pause.silence_ms` | `500` |
| locks[pause].priority | `100` | `ports.inputs.pause.priority` | `100` |
| locks[loop_closure].topic | `/stop_closing_loop` | `ports.inputs.loop_closure.topic` | `/stop_closing_loop` |
| locks[loop_closure].timeout | `0.0` | `ports.inputs.loop_closure.silence_ms` | (absent) |
| locks[loop_closure].priority | `200` | `ports.inputs.loop_closure.priority` | `200` |
| locks[joystick_lock].topic | `/joy_priority` | `ports.inputs.joystick_lock.topic` | `/joy_priority` |
| locks[joystick_lock].timeout | `0.0` | `ports.inputs.joystick_lock.silence_ms` | (absent) |
| locks[joystick_lock].priority | `100` | `ports.inputs.joystick_lock.priority` | `100` |

## Functional equivalence

### Paced runs, two of each side

The paced script has 1298 velocity messages (691 navigation, 428 joystick, 96 keyboard, 83 tablet), 148 lock messages (142 pause, 4 loop_closure, 2 joystick_lock), and 38 pairs of velocity messages of two inputs less than 1 ms apart (the generator makes 11 as bursts; the others come from the streams). A message is *forwarded* when the output topic carries its value.

### ROS 1 against Hypha

| input | sent | ROS 1 | Hypha | both | ROS 1 only | Hypha only |
|---|---|---|---|---|---|---|
| all | 1298 | 624 | 626 | 621 | 3 | 5 |
| navigation | 691 | 143 | 144 | 143 | 0 | 1 |
| joystick | 428 | 389 | 391 | 388 | 1 | 3 |
| keyboard | 96 | 53 | 51 | 51 | 2 | 0 |
| tablet | 83 | 39 | 40 | 39 | 0 | 1 |

### ROS 1 against Hypha, the repeat

| input | sent | ROS 1 | Hypha | both | ROS 1 only | Hypha only |
|---|---|---|---|---|---|---|
| all | 1298 | 621 | 626 | 620 | 1 | 6 |
| navigation | 691 | 144 | 144 | 143 | 1 | 1 |
| joystick | 428 | 389 | 391 | 389 | 0 | 2 |
| keyboard | 96 | 50 | 51 | 50 | 0 | 1 |
| tablet | 83 | 38 | 40 | 38 | 0 | 2 |

### What one node does to itself

ROS 1, the first run against its repeat:

| input | sent | run | repeat | both | run only | repeat only |
|---|---|---|---|---|---|---|
| all | 1298 | 624 | 621 | 618 | 6 | 3 |
| navigation | 691 | 143 | 144 | 143 | 0 | 1 |
| joystick | 428 | 389 | 389 | 387 | 2 | 2 |
| keyboard | 96 | 53 | 50 | 50 | 3 | 0 |
| tablet | 83 | 39 | 38 | 38 | 1 | 0 |

Hypha, the first run against its repeat:

| input | sent | run | repeat | both | run only | repeat only |
|---|---|---|---|---|---|---|
| all | 1298 | 626 | 626 | 625 | 1 | 1 |
| navigation | 691 | 144 | 144 | 143 | 1 | 1 |
| joystick | 428 | 391 | 391 | 391 | 0 | 0 |
| keyboard | 96 | 51 | 51 | 51 | 0 | 0 |
| tablet | 83 | 40 | 40 | 40 | 0 | 0 |

9 messages differ between the two ROS 1 runs and 2 between the two Hypha runs. 8 of them have a margin of at most 50 ms, the largest 5 ms: **the band is 5 ms**. 3 have no margin and a second message of the same input within 5 ms; 0 have neither.

### Every message that differs in the paced runs (12)

A message is listed when two of the four runs disagree on it: the two ROS 1 runs, the two Hypha runs, or the ROS 1 and the Hypha run of one pair. *margin* is the smallest shift of the message, in any of the four runs, that changes what the rules of twist_mux decide at the times that run sent its events (and what changes). *same input* is the time to the nearest message of the same input in any run. A message is explained by the timing when its margin is not more than the band, and by a second message of the same input when that is 5 ms or less away.

| value | input | second | ROS 1 | ROS 1 repeat | Hypha | Hypha repeat | burst | margin: what changes | same input | explained by |
|---|---|---|---|---|---|---|---|---|---|---|
| 96 | keyboard | 4.046 | yes | no | no | no | burst | 0.5 ms: tablet usable to expired at -0.5 ms | 0.34 ms | timing and same input |
| 165 | joystick | 5.855 | yes | no | yes | yes |  | more than 50 ms | 0.24 ms | same input |
| 551 | joystick | 15.110 | no | no | yes | yes | burst | more than 50 ms | 0.13 ms | same input |
| 842 | navigation | 19.504 | no | yes | yes | no | burst | 0.5 ms: keyboard expired to usable at +0.5 ms | 36.45 ms | timing |
| 843 | keyboard | 19.504 | yes | no | yes | yes | burst | 0.5 ms: tablet expired to usable at +0.5 ms | 61.75 ms | timing |
| 854 | tablet | 19.804 | yes | no | yes | yes | burst | 0.5 ms: joystick expired to usable at +0.5 ms | 234.27 ms | timing |
| 868 | navigation | 20.300 | no | no | no | yes |  | 5 ms: joystick expired to usable, tablet expired to usable at -5 ms | 30.38 ms | timing |
| 872 | tablet | 20.633 | no | no | yes | yes | burst | more than 50 ms | 0.25 ms | same input |
| 873 | keyboard | 20.633 | yes | no | no | no | burst | 0.5 ms: tablet usable to expired at -0.5 ms | 661.24 ms | timing |
| 1010 | joystick | 23.917 | yes | no | no | no |  | 0.5 ms: loop_closure locked to free at +0.5 ms | 11.80 ms | timing |
| 1062 | joystick | 24.615 | no | yes | yes | yes |  | more than 50 ms | 0.26 ms | same input |
| 1071 | joystick | 24.735 | no | yes | yes | yes |  | more than 50 ms | 0.56 ms | same input |

12 are explained by the timing or by a second message of the same input; 0 are not.

Each run against the rules of twist_mux applied to the times at which that run sent its events (no shift):

| run | as the rules say | not forwarded, rules say yes | forwarded, rules say no | of these, explained by nothing |
|---|---|---|---|---|
| ROS 1 | 1290 | 5 | 3 | 0 |
| ROS 1 repeat | 1293 | 5 | 0 | 0 |
| Hypha | 1298 | 0 | 0 | 0 |
| Hypha repeat | 1297 | 1 | 0 | 0 |

### Full run, 400 Hz (as run)

| input | sent | ROS 1 | Hypha | both | ROS 1 only | Hypha only |
|---|---|---|---|---|---|---|
| all | 10435 | 5712 | 5796 | 5710 | 2 | 86 |
| navigation | 5563 | 1576 | 1589 | 1575 | 1 | 14 |
| joystick | 3960 | 3887 | 3959 | 3887 | 0 | 72 |
| keyboard | 499 | 131 | 131 | 131 | 0 | 0 |
| tablet | 413 | 118 | 117 | 117 | 1 | 0 |

88 messages differ; 88 are explained by the timing or by a second message of the same input; 0 are not.

Each run against the rules of twist_mux applied to the times at which that run sent its events (no shift):

| run | as the rules say | not forwarded, rules say yes | forwarded, rules say no | of these, explained by nothing |
|---|---|---|---|---|
| ROS 1 | 10347 | 86 | 2 | 1 |
| Hypha | 10433 | 1 | 1 | 0 |

| value | input | second | ROS 1 | Hypha | burst | margin: what changes | same input | explained by |
|---|---|---|---|---|---|---|---|---|
| 39 | navigation | 0.486 | no | yes |  | more than 50 ms | 0.73 ms | same input |
| 250 | navigation | 1.541 | no | yes |  | more than 50 ms | 4.11 ms | same input |
| 276 | navigation | 1.671 | no | yes |  | more than 50 ms | 0.19 ms | same input |
| 325 | navigation | 1.916 | no | yes |  | more than 50 ms | 0.27 ms | same input |
| 349 | navigation | 2.037 | no | yes |  | more than 50 ms | 0.16 ms | same input |
| 741 | joystick | 3.994 | no | yes |  | more than 50 ms | 0.14 ms | same input |
| 743 | navigation | 3.995 | yes | no | burst | 0.5 ms: joystick usable to expired at -0.5 ms | 0.03 ms | timing and same input |
| 903 | joystick | 4.254 | no | yes |  | more than 50 ms | 2.46 ms | same input |
| 958 | joystick | 4.332 | no | yes | burst | more than 50 ms | 0.10 ms | same input |
| 1136 | joystick | 4.587 | no | yes | burst | more than 50 ms | 0.09 ms | same input |
| 1152 | joystick | 4.609 | no | yes | burst | more than 50 ms | 0.02 ms | same input |
| 1161 | joystick | 4.622 | no | yes | burst | more than 50 ms | 0.07 ms | same input |
| 1249 | joystick | 4.749 | no | yes |  | more than 50 ms | 1.48 ms | same input |
| 1252 | joystick | 4.752 | no | yes | burst | more than 50 ms | 0.04 ms | same input |
| 1253 | joystick | 4.754 | no | yes |  | more than 50 ms | 0.03 ms | same input |
| 1442 | joystick | 5.024 | no | yes |  | more than 50 ms | 0.37 ms | same input |
| 1444 | joystick | 5.027 | no | yes | burst | more than 50 ms | 0.02 ms | same input |
| 1445 | joystick | 5.029 | no | yes |  | more than 50 ms | 0.02 ms | same input |
| 1448 | joystick | 5.032 | no | yes | burst | more than 50 ms | 0.01 ms | same input |
| 1603 | joystick | 5.254 | no | yes |  | more than 50 ms | 0.13 ms | same input |
| 1890 | joystick | 5.664 | no | yes |  | more than 50 ms | 0.61 ms | same input |
| 1953 | joystick | 5.754 | no | yes |  | more than 50 ms | 0.37 ms | same input |
| 1955 | joystick | 5.757 | no | yes | burst | more than 50 ms | 0.06 ms | same input |
| 1991 | joystick | 5.809 | no | yes |  | more than 50 ms | 0.17 ms | same input |
| 2289 | joystick | 6.234 | no | yes |  | more than 50 ms | 0.30 ms | same input |
| 2291 | joystick | 6.237 | no | yes | burst | more than 50 ms | 0.30 ms | same input |
| 2707 | joystick | 6.929 | no | yes |  | more than 50 ms | 0.14 ms | same input |
| 2827 | joystick | 7.129 | no | yes |  | more than 50 ms | 0.19 ms | same input |
| 2880 | joystick | 7.217 | no | yes | burst | more than 50 ms | 0.03 ms | same input |
| 2881 | joystick | 7.219 | no | yes |  | more than 50 ms | 0.03 ms | same input |
| 2883 | joystick | 7.222 | no | yes | burst | more than 50 ms | 0.02 ms | same input |
| 2905 | joystick | 7.259 | no | yes |  | more than 50 ms | 0.24 ms | same input |
| 2922 | joystick | 7.287 | no | yes | burst | more than 50 ms | 0.02 ms | same input |
| 3208 | joystick | 7.764 | no | yes |  | more than 50 ms | 1.66 ms | same input |
| 3278 | joystick | 7.927 | no | yes |  | more than 50 ms | 1.07 ms | same input |
| 3299 | navigation | 8.781 | no | yes |  | more than 50 ms | 0.24 ms | same input |
| 4386 | navigation | 12.791 | no | yes |  | 0.5 ms: pause locked to free at +0.5 ms | 0.44 ms | timing and same input |
| 4403 | navigation | 12.876 | no | yes |  | more than 50 ms | 0.14 ms | same input |
| 4421 | navigation | 12.967 | no | yes |  | 6 ms: joystick_lock free to locked at +6 ms | 2.79 ms | same input |
| 4603 | joystick | 13.875 | no | yes |  | more than 50 ms | 0.07 ms | same input |

and 48 more.

Each output was matched to its message by `linear.x`; `linear.y` must be the input's index.

| run | outputs | wrong `linear.y` | messages output twice | outputs of a lock row | probe.log |
|---|---|---|---|---|---|
| ROS 1 paced | 624 | 0 | 0 | 0 | ros_probe: 624 outputs received |
| ROS 1 paced-repeat | 621 | 0 | 0 | 0 | ros_probe: 621 outputs received |
| ROS 1 full | 5712 | 0 | 0 | 0 | ros_probe: 5712 outputs received |
| Hypha paced | 626 | 0 | 0 | 0 | [2026-11-27T03:33:17.857Z] [WARN] [hypha/transport] hypha_iceoryx2: the data service is in use by another endpoint, attempt 1: PublishSubscribeCreateError(AlreadyExists)
hypha_probe: 626 outputs received, 0 frames lost before the probe read them |
| Hypha paced-repeat | 626 | 0 | 0 | 0 | hypha_probe: 626 outputs received, 0 frames lost before the probe read them |
| Hypha full | 5796 | 0 | 0 | 0 | hypha_probe: 5796 outputs received, 0 frames lost before the probe read them |

## Performance, Paced run (50 Hz)

|  | ROS 1 | Hypha |
|---|---|---|
| velocity messages sent | 1298 (43.8 Hz) | 1298 (43.8 Hz) |
| outputs | 624 (21.0 Hz) | 626 (21.1 Hz) |
| input to output, min | 0.167 ms | 0.024 ms |
| input to output, median | 0.714 ms | 0.269 ms |
| input to output, p99 | 4.847 ms | 2.104 ms |
| input to output, worst | 9.649 ms | 4.058 ms |
| CPU of the node, mean | 1.1 % of one CPU | 0.5 % of one CPU |
| CPU of the node, max of 1 s samples | 3.0 % of one CPU | 2.0 % of one CPU |
| resident memory, mean | 10.5 MB | 7.6 MB |
| resident memory, max | 10.5 MB | 7.6 MB |

Node log (what the node itself printed):

- ROS 1: 7 lines, 0 with warn, error or fatal.
- Hypha: 50 lines, 25 with warn, error or fatal:
  - `[2026-11-27T03:33:18.391Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) never arrived: no sample for 506 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:33:18.392Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'joystick' (/joy_vel) never arrived: no sample for 506 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:33:18.392Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'keyboard' (/key_vel) never arrived: no sample for 506 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:33:18.392Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) never arrived: no sample for 506 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:33:23.546Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) is stale: newest sample is 529 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:33:25.324Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) is stale: newest sample is 503 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:33:25.626Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) is stale: newest sample is 522 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:33:27.109Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'keyboard' (/key_vel) is stale: newest sample is 505 ms old, silence_ms = 500 (advisory)`
  - and 17 more

## Performance, Full run (400 Hz)

|  | ROS 1 | Hypha |
|---|---|---|
| velocity messages sent | 10435 (351.4 Hz) | 10435 (351.4 Hz) |
| outputs | 5712 (192.3 Hz) | 5796 (195.2 Hz) |
| input to output, min | 0.105 ms | 0.017 ms |
| input to output, median | 0.492 ms | 0.178 ms |
| input to output, p99 | 2.063 ms | 1.747 ms |
| input to output, worst | 8.082 ms | 13.538 ms |
| CPU of the node, mean | 5.3 % of one CPU | 2.6 % of one CPU |
| CPU of the node, max of 1 s samples | 10.9 % of one CPU | 4.9 % of one CPU |
| resident memory, mean | 10.6 MB | 9.0 MB |
| resident memory, max | 10.6 MB | 9.0 MB |

Node log (what the node itself printed):

- ROS 1: 7 lines, 0 with warn, error or fatal.
- Hypha: 40 lines, 20 with warn, error or fatal:
  - `[2026-11-27T03:35:41.958Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:35:41.958Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'joystick' (/joy_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:35:41.959Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'keyboard' (/key_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:35:41.959Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:35:49.191Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) is stale: newest sample is 501 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:35:50.935Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) is stale: newest sample is 699 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:35:50.936Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'joystick' (/joy_vel) is stale: newest sample is 510 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-27T03:35:54.151Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'pause' (/pause_navigation) is stale: newest sample is 500 ms old, silence_ms = 500`
  - and 12 more

## Method and limits

- Six runs, one after the other, each alone in its container on the same cpuset: the paced run
  (the fastest velocity input at the paced rate), the paced run again, and the full run, for ROS 1
  and for Hypha. The paced run twice is what shows what one node does to itself: the same script,
  the same input file, the same binary, and the outputs still differ in the messages that sit at
  an edge. The full run is the performance measurement and is compared as run.
- The comparison configuration has a finite timeout on every velocity input (0.5 s, `silence_ms`
  500) and on the lock `pause`, and none on the other two locks. This avoids the three decisions
  of the port that differ from ROS (`timeout: 0.0` of a velocity input is 3600 s, priorities
  outside 0..255 are refused, an untimed lock has no `silence_ms`): see the parameter mapping and
  `reports/twist_mux.md`. The comparison does not test them. The Hypha node reads
  `compare/twist_mux/twist_mux.toml`, the production file with `silence_ms = 500` on `pause`.
- The probe replays the events of the input file on the monotonic clock. `t_sent` is taken just
  before the publish call, `t_received` on entering the callback of the output topic. An output is
  matched to its message by `linear.x` (the message's sequence number); `linear.y` carries its
  input index and must match (see the table above). The twist has no header stamp.
- Input to output time is `t_received - t_sent` of a forwarded message. It includes the probe's
  publish and receive work, the transport both ways (ROS 1: TCPROS over loopback; the probe's
  subscriber asks for `tcp_nodelay`, the node's subscribers do not; Hypha: iceoryx2 shared
  memory) and the node's step. It is not the node's step time.
- The ROS 1 probe is Python (`rospy`): serialisation, the GIL and TCPROS are in its cost. It
  sleeps until 0.3 ms before an event and waits in a loop for the rest, so under load it wakes late
  and then sends the events it owes one after the other. The Hypha probe is C++ and has one thread
  that sends and receives: a callback runs only inside `runFor`, which the probe calls while it
  waits and once more after each send, so a probe that is late for an event receives the outputs
  that came only when it next calls it. Both probes therefore add delay to a late event that is
  not the node's; the Hypha probe reports the frames its subscriber lost (`probe.log` in the
  table above).
- A *reference* applies the rules of twist_mux to the times at which each run sent its events
  (priority, expiry after the timeout, lock priority, an expired timed lock counts as locked,
  the first input of the list wins a tie) and gives the verdict for every message, and its
  margin: the smallest shift of that one message, up to 50 ms in steps of 0.5 ms, that changes
  the verdict. It uses send times, not receive times, so a message that the node saw a
  millisecond later than the probe sent it can differ from the reference by that millisecond:
  that is the margin. The reference is this report's reading of the rules, not the node.
- The band is the largest margin among the messages that one side forwards in one of its two paced
  runs and not in the other. A difference between the sides with a margin inside the band is a
  timing difference that the same node shows against itself; one with a second message of the
  same input within 2 ms is the queue of one of the ROS 1 subscribers (the port has none, see
  `reports/twist_mux.md`); any other is a finding.
- The node's CPU share and resident memory come from `/proc/<pid>/stat` and `/proc/<pid>/status`
  once a second during the `duration_s` seconds after the probe starts sending, by
  `compare/sample_process.sh`. `roscore` and the probe are not in the numbers. The ROS 1 node
  also runs the 1 Hz diagnostics timer that the port does not have (not ported: Hypha has no
  diagnostics publisher yet). The Hypha node prints one line to its console per velocity message
  (`HYPHA_LOG_DEBUG("Priority = {}")`), because the port's parameter file has no `[log]` table and the
  default level is `debug`: those lines (the node log line count above) and their cost are in the
  Hypha numbers. ROS 1 at its default level prints nothing per message.
- The nodes are not instrumented. The Hypha port is built Release; the ROS 1 binary is the
  one the package archive ships. Each run happens once, the paced run twice: there is no spread to
  quote besides that. The host's load is above; the Docker VM shares the machine.

## Notes on the differences (written by hand from the run of 2026-11-26, Hypha commit `e92bcf76a345`)

Not computed by `compare-ros.sh`: they read the tables above, and a repeat of the run can change
the numbers and so these sentences.

- **Paced runs: no unexplained difference.** The two sides forward about 625 of the 1298 velocity
  messages and differ in 6 (first pair) and 7 (repeat). Nine messages differ in some pair. Six of
  them are within 0.5 ms of a decision edge (a burst of two inputs); the band, the largest
  margin among the messages on which a node differs from itself, is 0.5 ms (4 messages between the
  two ROS 1 runs, 1 between the two Hypha runs). The other three (165, 551, 872) have a second
  message of their own input less than a millisecond away.
- **Two messages of one input less than a millisecond apart (165, 551, 872).** ROS 1 forwards
  only the second of the two for 165 and 551 in both runs, and for 872 in the repeat (in the first
  run it forwards both); Hypha forwards both in every run. This is the queue of one of the ROS 1
  subscribers against the port's `Arrivals` port, which keeps every sample
  (`reports/twist_mux.md`: "the queue of 1 has no counterpart"). It is a difference of the two
  nodes, not of the timing: it does not go away with a shift of up to 50 ms. Whether a ROS 1 node
  keeps both depends on whether its callback ran between the two messages (872).
- **Two inputs less than a millisecond apart (96, 552, 842, 843, 854, 873).** The rules decide on
  the order in which the node sees the two, which is the order of two transports (TCPROS on two
  sockets, two iceoryx2 services). In the four cases of a keyboard message (priority 90) next to a
  higher-priority message (96, 552, 843, 873) ROS 1 forwarded the keyboard message in at least
  one run and Hypha in none. In 96 the tablet message (100) was sent 0.19 ms before the keyboard
  message, and both ROS 1 runs forwarded the keyboard message, so ROS 1 saw it first; both Hypha
  runs did not. A hypothesis, not tested: a Hypha step looks at every input that has arrived by the
  time it runs, so a high-priority message that arrived with the keyboard message masks it; a ROS 1
  callback sees only what its own message's callback has set. Four cases are not a result.
- **Full run: as run, not a comparison.** ROS 1 did not forward 217 of 10435 messages that the
  rules, applied to the send times, say it should (2.1 %), Hypha 8 (and it forwarded one that the
  rules say it should not). Of the ROS 1 217, 213 have a second message of the same input within
  5 ms, one is at a decision edge (margin 0.5 ms), and 3 (values 10118, 10165, 10342, the nearest
  second message 5.5 to 8 ms away) have neither. The 5 ms is a threshold chosen after the first run
  showed distances up to 3.4 ms (with 2 ms, 32 would have been left over). All of the Hypha 9 have a
  second message of the same input within 5 ms (2 are also at an edge). The report does not say where a
  message was lost (the probe, the transport or the node); for the Hypha probe, its subscriber lost
  no frame.
- **Performance.** All six hosts' load averages are far above 4 (85.5 down to 14.6): every number is
  preliminary. At the paced rate (44 messages per second in, 21 out) the two nodes are alike:
  1.0 % of a CPU each, input to output median 0.59 ms against 0.64 ms. At the full rate (351 in,
  188 and 195 out) the ROS 1 node needs 5.6 % and the Hypha node 6.1 % of a CPU, and the median
  is 0.49 ms against 0.61 ms, p99 3.6 ms against 8.4 ms, worst 16.6 ms against 23.4 ms. The
  Hypha numbers include 10 428 debug lines of the node itself in the full run (the default log
  level); the ROS 1 numbers include its 1 Hz diagnostics timer. Resident memory: 10.5 to 10.6 MB
  against 7.6 MB. These differences are inside what the load can do: the paced runs of the two
  sides were measured at loads of 85.5 and 55.1, the full runs at 19.4 and 14.6.
- **First run of the Hypha probe.** An earlier run of this comparison, with a Hypha probe that
  received only while it waited for the next event, showed Hypha input to output times of up to
  270 ms and 7 joystick messages of one paced run not forwarded, which the repeat and the later
  runs do not show. The probe was late for its events (the host's load) and received nothing while it
  was; it now receives before each send and reports the frames its subscriber lost (0 in all
  three Hypha runs above). The cause is inferred from the probe's send times, not tested against
  the earlier probe again.

