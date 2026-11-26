# Compare with ROS 1: twist_mux

**Preliminary: host under load.** The 1 minute load average of the host at the start of each run was: ROS 1 paced 85.5, ROS 1 paced-repeat 36.96, ROS 1 full 19.43, Hypha paced 55.12, Hypha paced-repeat 24.97, Hypha full 14.63 (a final measurement needs every run below 4). Read the timing and CPU numbers as an order of magnitude, not as a result.

Run on 2026-11-26T23:45:42Z. Load average (1, 5, 15 minutes) of the Docker VM when each container started: ROS 1 paced 6.30 3.98 2.65, ROS 1 paced-repeat 2.20 3.27 2.51, ROS 1 full 0.82 2.63 2.34, Hypha paced 3.84 3.66 2.60, Hypha paced-repeat 1.34 2.94 2.42, Hypha full 0.63 2.38 2.26.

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
| all | 1298 | 626 | 624 | 622 | 4 | 2 |
| navigation | 691 | 144 | 144 | 144 | 0 | 0 |
| joystick | 428 | 389 | 391 | 389 | 0 | 2 |
| keyboard | 96 | 53 | 50 | 50 | 3 | 0 |
| tablet | 83 | 40 | 39 | 39 | 1 | 0 |

### ROS 1 against Hypha, the repeat

| input | sent | ROS 1 | Hypha | both | ROS 1 only | Hypha only |
|---|---|---|---|---|---|---|
| all | 1298 | 624 | 625 | 621 | 3 | 4 |
| navigation | 691 | 143 | 144 | 143 | 0 | 1 |
| joystick | 428 | 389 | 391 | 389 | 0 | 2 |
| keyboard | 96 | 53 | 50 | 50 | 3 | 0 |
| tablet | 83 | 39 | 40 | 39 | 0 | 1 |

### What one node does to itself

ROS 1, the first run against its repeat:

| input | sent | run | repeat | both | run only | repeat only |
|---|---|---|---|---|---|---|
| all | 1298 | 626 | 624 | 623 | 3 | 1 |
| navigation | 691 | 144 | 143 | 143 | 1 | 0 |
| joystick | 428 | 389 | 389 | 389 | 0 | 0 |
| keyboard | 96 | 53 | 53 | 52 | 1 | 1 |
| tablet | 83 | 40 | 39 | 39 | 1 | 0 |

Hypha, the first run against its repeat:

| input | sent | run | repeat | both | run only | repeat only |
|---|---|---|---|---|---|---|
| all | 1298 | 624 | 625 | 624 | 0 | 1 |
| navigation | 691 | 144 | 144 | 144 | 0 | 0 |
| joystick | 428 | 391 | 391 | 391 | 0 | 0 |
| keyboard | 96 | 50 | 50 | 50 | 0 | 0 |
| tablet | 83 | 39 | 40 | 39 | 0 | 1 |

4 messages differ between the two ROS 1 runs and 1 between the two Hypha runs. 4 of them have a margin of at most 50 ms, the largest 0.5 ms: **the band is 0.5 ms**. 1 have no margin and a second message of the same input within 5 ms; 0 have neither.

### Every message that differs in the paced runs (9)

A message is listed when two of the four runs disagree on it: the two ROS 1 runs, the two Hypha runs, or the ROS 1 and the Hypha run of one pair. *margin* is the smallest shift of the message, in any of the four runs, that changes what the rules of twist_mux decide at the times that run sent its events (and what changes). *same input* is the time to the nearest message of the same input in any run. A message is explained by the timing when its margin is not more than the band, and by a second message of the same input when that is 5 ms or less away.

| value | input | second | ROS 1 | ROS 1 repeat | Hypha | Hypha repeat | burst | margin: what changes | same input | explained by |
|---|---|---|---|---|---|---|---|---|---|---|
| 96 | keyboard | 4.046 | yes | yes | no | no | burst | 0.5 ms: tablet usable to expired at -0.5 ms | 0.69 ms | timing and same input |
| 165 | joystick | 5.855 | no | no | yes | yes |  | more than 50 ms | 0.14 ms | same input |
| 551 | joystick | 15.110 | no | no | yes | yes | burst | more than 50 ms | 0.19 ms | same input |
| 552 | keyboard | 15.110 | yes | no | no | no | burst | 0.5 ms: joystick usable to expired at -0.5 ms | 4394.81 ms | timing |
| 842 | navigation | 19.504 | yes | no | yes | yes | burst | 0.5 ms: keyboard expired to usable, tablet expired to usable at +0.5 ms | 29.87 ms | timing |
| 843 | keyboard | 19.504 | no | yes | no | no | burst | 0.5 ms: tablet expired to usable at +0.5 ms | 55.64 ms | timing |
| 854 | tablet | 19.804 | yes | yes | no | yes | burst | 0.5 ms: joystick expired to usable at +0.5 ms | 233.59 ms | timing |
| 872 | tablet | 20.633 | yes | no | yes | yes | burst | more than 50 ms | 0.24 ms | same input |
| 873 | keyboard | 20.633 | yes | yes | no | no | burst | 0.5 ms: tablet usable to expired at -0.5 ms | 662.96 ms | timing |

9 are explained by the timing or by a second message of the same input; 0 are not.

Each run against the rules of twist_mux applied to the times at which that run sent its events (no shift):

| run | as the rules say | not forwarded, rules say yes | forwarded, rules say no | of these, explained by nothing |
|---|---|---|---|---|
| ROS 1 | 1292 | 3 | 3 | 0 |
| ROS 1 repeat | 1292 | 4 | 2 | 0 |
| Hypha | 1296 | 2 | 0 | 0 |
| Hypha repeat | 1297 | 1 | 0 | 0 |

### Full run, 400 Hz (as run)

| input | sent | ROS 1 | Hypha | both | ROS 1 only | Hypha only |
|---|---|---|---|---|---|---|
| all | 10435 | 5579 | 5790 | 5571 | 8 | 219 |
| navigation | 5563 | 1540 | 1590 | 1540 | 0 | 50 |
| joystick | 3960 | 3792 | 3952 | 3785 | 7 | 167 |
| keyboard | 499 | 130 | 131 | 130 | 0 | 1 |
| tablet | 413 | 117 | 117 | 116 | 1 | 1 |

227 messages differ; 227 are explained by the timing or by a second message of the same input; 0 are not.

Each run against the rules of twist_mux applied to the times at which that run sent its events (no shift):

| run | as the rules say | not forwarded, rules say yes | forwarded, rules say no | of these, explained by nothing |
|---|---|---|---|---|
| ROS 1 | 10218 | 217 | 0 | 3 |
| Hypha | 10426 | 8 | 1 | 0 |

| value | input | second | ROS 1 | Hypha | burst | margin: what changes | same input | explained by |
|---|---|---|---|---|---|---|---|---|
| 55 | navigation | 0.566 | no | yes |  | more than 50 ms | 0.17 ms | same input |
| 133 | navigation | 0.956 | no | yes |  | more than 50 ms | 3.41 ms | same input |
| 164 | navigation | 1.111 | no | yes |  | more than 50 ms | 3.29 ms | same input |
| 167 | navigation | 1.126 | no | yes |  | more than 50 ms | 0.45 ms | same input |
| 196 | navigation | 1.271 | no | yes |  | more than 50 ms | 0.43 ms | same input |
| 241 | navigation | 1.496 | no | yes |  | more than 50 ms | 0.11 ms | same input |
| 257 | navigation | 1.576 | no | yes |  | more than 50 ms | 2.72 ms | same input |
| 270 | navigation | 1.641 | no | yes |  | more than 50 ms | 0.08 ms | same input |
| 271 | navigation | 1.646 | no | yes |  | more than 50 ms | 0.02 ms | same input |
| 283 | navigation | 1.707 | no | yes |  | more than 50 ms | 0.36 ms | same input |
| 313 | navigation | 1.856 | no | yes |  | more than 50 ms | 3.40 ms | same input |
| 337 | navigation | 1.977 | no | yes |  | more than 50 ms | 0.38 ms | same input |
| 395 | navigation | 2.266 | no | yes |  | more than 50 ms | 0.17 ms | same input |
| 426 | navigation | 2.421 | no | yes |  | more than 50 ms | 0.17 ms | same input |
| 502 | navigation | 2.801 | no | yes |  | more than 50 ms | 0.29 ms | same input |
| 615 | navigation | 3.367 | no | yes |  | more than 50 ms | 0.28 ms | same input |
| 616 | navigation | 3.371 | no | yes |  | more than 50 ms | 0.02 ms | same input |
| 635 | navigation | 3.466 | no | yes |  | more than 50 ms | 1.65 ms | same input |
| 665 | navigation | 3.616 | no | yes |  | more than 50 ms | 0.18 ms | same input |
| 691 | navigation | 3.746 | no | yes |  | more than 50 ms | 0.15 ms | same input |
| 692 | navigation | 3.751 | no | yes |  | more than 50 ms | 0.02 ms | same input |
| 741 | joystick | 3.994 | no | yes |  | more than 50 ms | 0.13 ms | same input |
| 758 | joystick | 4.019 | no | yes |  | more than 50 ms | 0.73 ms | same input |
| 803 | joystick | 4.094 | no | yes |  | more than 50 ms | 0.15 ms | same input |
| 851 | joystick | 4.174 | no | yes |  | more than 50 ms | 0.29 ms | same input |
| 1001 | joystick | 4.394 | no | yes |  | more than 50 ms | 2.32 ms | same input |
| 1018 | joystick | 4.419 | no | yes | burst | more than 50 ms | 0.31 ms | same input |
| 1158 | joystick | 4.619 | no | yes |  | more than 50 ms | 0.50 ms | same input |
| 1182 | joystick | 4.652 | no | yes | burst | more than 50 ms | 0.02 ms | same input |
| 1512 | joystick | 5.124 | no | yes |  | more than 50 ms | 0.18 ms | same input |
| 1584 | joystick | 5.227 | no | yes | burst | more than 50 ms | 0.11 ms | same input |
| 1603 | joystick | 5.254 | no | yes |  | more than 50 ms | 1.79 ms | same input |
| 1703 | joystick | 5.397 | no | yes | burst | more than 50 ms | 2.05 ms | same input |
| 1704 | joystick | 5.399 | no | yes | burst | more than 50 ms | 0.73 ms | same input |
| 1719 | joystick | 5.419 | no | yes | burst | more than 50 ms | 0.46 ms | same input |
| 1787 | joystick | 5.517 | no | yes |  | more than 50 ms | 0.12 ms | same input |
| 1831 | joystick | 5.579 | no | yes | burst | more than 50 ms | 0.44 ms | same input |
| 1833 | joystick | 5.582 | no | yes |  | more than 50 ms | 0.02 ms | same input |
| 1861 | joystick | 5.622 | no | yes | burst | more than 50 ms | 0.78 ms | same input |
| 1864 | joystick | 5.627 | no | yes | burst | more than 50 ms | 0.02 ms | same input |

and 187 more.

Each output was matched to its message by `linear.x`; `linear.y` must be the input's index.

| run | outputs | wrong `linear.y` | messages output twice | outputs of a lock row | probe.log |
|---|---|---|---|---|---|
| ROS 1 paced | 626 | 0 | 0 | 0 | ros_probe: 626 outputs received |
| ROS 1 paced-repeat | 624 | 0 | 0 | 0 | ros_probe: 624 outputs received |
| ROS 1 full | 5579 | 0 | 0 | 0 | ros_probe: 5579 outputs received |
| Hypha paced | 624 | 0 | 0 | 0 | hypha_probe: 624 outputs received, 0 frames lost before the probe read them |
| Hypha paced-repeat | 625 | 0 | 0 | 0 | hypha_probe: 625 outputs received, 0 frames lost before the probe read them |
| Hypha full | 5790 | 0 | 0 | 0 | hypha_probe: 5790 outputs received, 0 frames lost before the probe read them |

## Performance, Paced run (50 Hz)

|  | ROS 1 | Hypha |
|---|---|---|
| velocity messages sent | 1298 (43.8 Hz) | 1298 (43.8 Hz) |
| outputs | 626 (21.1 Hz) | 624 (21.0 Hz) |
| input to output, min | 0.209 ms | 0.196 ms |
| input to output, median | 0.588 ms | 0.642 ms |
| input to output, p99 | 5.891 ms | 4.850 ms |
| input to output, worst | 16.197 ms | 13.800 ms |
| CPU of the node, mean | 1.0 % of one CPU | 1.0 % of one CPU |
| CPU of the node, max of 1 s samples | 2.0 % of one CPU | 3.0 % of one CPU |
| resident memory, mean | 10.5 MB | 7.6 MB |
| resident memory, max | 10.5 MB | 7.6 MB |

Node log (what the node itself printed):

- ROS 1: 7 lines, 0 with warn, error or fatal.
- Hypha: 1349 lines, 26 with warn, error or fatal:
  - `[2026-11-26T23:46:26.133Z] [WARN] [hypha/transport] hypha_iceoryx2: the data service is in use by another endpoint, attempt 1: PublishSubscribeCreateError(AlreadyExists)`
  - `[2026-11-26T23:46:26.749Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) never arrived: no sample for 502 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:46:26.750Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'joystick' (/joy_vel) never arrived: no sample for 502 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:46:26.750Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'keyboard' (/key_vel) never arrived: no sample for 502 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:46:26.750Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) never arrived: no sample for 502 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:46:31.823Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) is stale: newest sample is 533 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:46:33.595Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) is stale: newest sample is 504 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:46:33.881Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) is stale: newest sample is 507 ms old, silence_ms = 500 (advisory)`
  - and 18 more

## Performance, Full run (400 Hz)

|  | ROS 1 | Hypha |
|---|---|---|
| velocity messages sent | 10435 (351.4 Hz) | 10435 (351.5 Hz) |
| outputs | 5579 (187.9 Hz) | 5790 (195.1 Hz) |
| input to output, min | 0.104 ms | 0.105 ms |
| input to output, median | 0.492 ms | 0.609 ms |
| input to output, p99 | 3.598 ms | 8.420 ms |
| input to output, worst | 16.589 ms | 23.390 ms |
| CPU of the node, mean | 5.6 % of one CPU | 6.1 % of one CPU |
| CPU of the node, max of 1 s samples | 12.7 % of one CPU | 10.8 % of one CPU |
| resident memory, mean | 10.6 MB | 7.6 MB |
| resident memory, max | 10.6 MB | 7.6 MB |

Node log (what the node itself printed):

- ROS 1: 7 lines, 0 with warn, error or fatal.
- Hypha: 10468 lines, 20 with warn, error or fatal:
  - `[2026-11-26T23:48:49.403Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:48:49.403Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'joystick' (/joy_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:48:49.403Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'keyboard' (/key_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:48:49.403Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) never arrived: no sample for 501 ms, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:48:56.625Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'tablet' (/tab_vel) is stale: newest sample is 501 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:48:58.368Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'navigation' (/nav_vel) is stale: newest sample is 698 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:48:58.368Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'joystick' (/joy_vel) is stale: newest sample is 508 ms old, silence_ms = 500 (advisory)`
  - `[2026-11-26T23:49:01.586Z] [WARN] [hypha] hypha: cycle 'twist_mux' input 'pause' (/pause_navigation) is stale: newest sample is 500 ms old, silence_ms = 500`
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

