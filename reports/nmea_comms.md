# nmea_comms: change description

Port of `ros-drivers/nmea_comms` (jade-devel, 0117831, 1.2.0) to Hypha. Two nodes, `nmea_serial_node`
and `nmea_socket_node`, with the shared reader and writer. Upstream facts, licence and the message
origin: `ports/nmea_comms/UPSTREAM.md`.

## Decisions

**Target.** Both nodes are `hypha::ApplicationNode`, started by `hypha::runNode`. Rule: guide section
10.1, "it owns worker threads". The serial node has a reader thread per connection and a 1 s timer
for the connection retry; the socket node has a listener thread and one reader thread per client.
Neither has work that a cycle step would run, so no `CycleNode`.

**Upstream items.**

| ROS 1 item | Became |
|---|---|
| serial `nh.advertise<Sentence>("nmea_sentence", 5)` on the reader thread | `node.advertise<nmea_msgs::Sentence>("nmea_sentence")`, `[ports.outputs.nmea_sentence]` = `/nmea_sentence`; published from the reader thread |
| serial `nh.subscribe("nmea_sentence_out", 5, tx)` created on the reader thread | `node.subscribe<...>("nmea_sentence_out", transmit)` in `setup()`, `[ports.inputs.nmea_sentence_out]` = `/nmea_sentence_out`. The queue of 5 has no counterpart; the manifest shows the topic policy depth 32 (guide section 4, queue sizing) |
| serial `ros::Timer` 1 s calling `manage_connection` | `node.timer(1 s, manage_connection)`; one attempt per tick. The upstream `while (ros::ok())` retry loop blocked the callback, which section 10.2 forbids (finding "ugly: connection retry") |
| socket `dummy_pub` (`nmea_sentence`) and `dummy_sub` (no-op, a rospy workaround) | dropped. The one advertised publisher exists for the life of the node, which is what the dummy publisher was for; the no-op subscriber has no work |
| socket `ros::AsyncSpinner` | dropped; `runNode` runs the node |
| socket accept loop on `main` | listener thread, started in `started()`; `socket`, `bind` (retry every 1 s, as upstream), `listen`, `accept` unchanged |
| socket per-client `nh.subscribe` in each reader thread | one subscriber in `setup()`, which writes to every live connection (finding "ugly: per-connection subscriber") |
| serial `port` (string, `/dev/ttyUSB0`), `baud` (int, 115200), `frame_id` (`navsat`) | `hypha::config().required<...>` in the constructor; values in `config/nmea_serial_node.toml`; `port` `nonempty()`, `baud` `range(9600, 115200)` |
| socket `port` (int, 29500), `frame_id` | `required<int>("port", range(1, 65535))`, `required<std::string>("frame_id")`; values in `config/nmea_socket_node.toml` |
| `ros::init` names `nmea_serial_node` / `nmea_socket_node` | `runNode(..., "nmea_serial_node")` / `"nmea_socket_node"`; `[node].name` the same |
| `tee.launch` remaps | none in hypha. The two TOMLs carry the root-namespace topics of upstream's defaults. The tee wiring (serial output to the socket's input, socket input to the TCP clients) needs a second socket TOML and is not ported |
| `ros::Time::now()` for a sentence stamp | `hypha::toRosTime(hypha::now())` at the read, as upstream stamped at the read; `frame_id` unchanged |
| `ros::ok()` | `hypha::ok()` in the writer; `threads_active` (an atomic) and the listener's stop flag, set by the destructor |
| `ros::shutdown()` on a device or socket failure | `failRun(reason)`: the run ends as failed, exit 70, so `restart = "on-failure"` restarts the unit. Guide section 10.4 names failRun for a failure |
| `pub.shutdown()` / `sub.shutdown()` on hangup | removal from the connection registry, then `close(fd)`. There is no hypha endpoint shutdown (finding "no endpoint shutdown") |
| `boost::thread`, `timed_join`, `interrupt` | `std::thread`; a finished flag and `join()`. The `interrupt` fallback has no std counterpart; readers leave their 500 ms poll when `threads_active` is 0 |
| `ROS_*` macros | `HYPHA_LOG_*` with the same texts; `ROS_DEBUG_COND` is an `if` |
| `publisher.publish(msg)` unchecked | checked, with a throttled warning (guide section 5 row) |

**Rules that decided the non-obvious edits.**
- Section 2.1: the framing and the I/O lines of `rx.cpp` (`poll`, the `FIONREAD` wait, `read`, the
  `strchr` split, `memmove`) are unchanged. The `static` sentence buffer is kept and guarded by the
  publish lock.
- Section 2.1 comments: removed comments were attached to removed code only (the boost join branch,
  the commented-out `//ros::shutdown();` line in `tx.cpp`, the rospy comment block, the no-op
  callback, "Start ROS spinning in the background.").
- Section 8 "do not work around a gap": no writer thread was added for the blocking device write
  (finding "blocking device write"). The upstream blocking write is kept.
- Fatal errors are failures: `failRun`, exit 70. The upstream exit 0 of `ros::shutdown()` was not kept.
- Unsupported baud rate: upstream logged FATAL, called `ros::shutdown()` and fell through to open the
  device and divide by the baud rate (a division by zero for baud 0). The port logs, calls
  `failRun` and returns.
- Sentences published while no device is connected are dropped, as upstream did (no subscriber
  existed then). Not approved by the user; see "not finished".

**Files.** `inc/nmea_comms/rx.h`, `inc/nmea_comms/tx.h` (include guards added; `tx.h` includes `rx.h`
for `FailFunction`), `src/rx.cpp`, `src/tx.cpp`, `src/serial_node.cpp`, `src/socket_node.cpp`,
`msg/Sentence.msg`, `config/*.toml`, `launch/nmea_comms.toml`, `CMakeLists.txt`,
`test/test_nmea_comms.cpp`, `test/nmea_serial_test.toml`, `test/startup_exit_code.cmake`,
`test/data/sample.nmea`.

**Test names.** The three upstream tests keep their names and expectations: `NMEASocketTest.basic_rx_test`,
`NMEASocketTest.multi_rx_test`, `NMEASocketTest.basic_tx_test`. The rostest harness is replaced by
gtest with each node as a process on the test's bus domain.

## Guide section 9 checklist

- [x] **Logic files have no diff, except the section 5 edits.** No section 5 edit was needed. The
  framing lines are unchanged (`diff .upstream/nmea_comms/src/rx.cpp ports/nmea_comms/src/rx.cpp`:
  every changed line is a log, time, publish, thread, or the failure path). `logic_changed=0` in
  `ports/nmea_comms/METRICS`.
- [x] **No file was reformatted. No comment was removed except with its code.** Removed comments:
  `rx.cpp` "Thread joined cleanly." (boost join branch); `tx.cpp` `//ros::shutdown();` (commented-out
  code); `socket_node.cpp` "Dummy publisher and subscriber." and the rospy block (the three lines
  citing ros_comm issue 129 and the rospy bug), "noop", "Start ROS spinning in the background.".
- [x] **Every test that existed before exists and passes.** `basic_rx_test`, `multi_rx_test`,
  `basic_tx_test`: ctest `nmea_socket_rx`, `nmea_socket_multi_rx`, `nmea_socket_tx`, all passed. No
  serial test existed upstream. The rostest launch `socket_node.test` is replaced by these entries.
- [ ] **The step has tests for usable, stale and never-arrived inputs.** Not applicable: an
  `ApplicationNode` has no step (guide section 10.10), and freshness is judged for cycle inputs only.
- [x] **No ROS header, `ros::` name or catkin call remains.** `grep -rnE '#include <ros/|ros::|catkin'
  ports/nmea_comms --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'`
  prints nothing.
- [x] **Every topic comes from `[ports.*]`.** No topic literal in `src/` or `inc/` (`grep '"/'` empty).
  Test code names `/nmea_sentence` for its own endpoints, as the test is a bus peer.
- [x] **Every tuning value comes from the TOML file, with range checks.** `port` nonempty, `baud`
  range(9600, 115200), socket `port` range(1, 65535). `frame_id` is free text. The baud membership
  (5 values) is not checked at start (finding "no one-of constraint"); `baud = 300` exits 78 at start,
  `baud = 12345` exits 70 at the first connection.
- [ ] **Every input port has a `silence_ms`.** Not applicable (`ApplicationNode`, section 10.1).
- [x] **No input has an age limit besides `silence_ms`.** No age check in the port.
- [ ] **The response to each missing or stale input is explicit and approved.** Not applicable to the
  verdicts. Open: the response when no device is connected (a sentence on `nmea_sentence_out` is
  dropped, as upstream did). This needs the user's approval; it was not chosen by the port.
- [x] **`main` only calls `hypha::runNode`.** Both nodes; a second argument exits 2 (checked).
- [x] **The logged snapshot shows the expected topics and period.** `hypha topic echo
  /nmea_serial_node/introspection`: configuration rows `port`, `baud`, `frame_id`, the two topic
  rows, the publisher `/nmea_sentence` and subscriber `/nmea_sentence_out` with type
  `nmea_msgs/Sentence`, subscriber queue_depth 32. Socket manifest not inspected.
- [x] **Step 7 was done on the bus, results recorded below** (item 7 not done; see Step 7).
- [x] **A `hypha launch` unit and an installed TOML exist.** `launch/nmea_comms.toml` (two units),
  `config/*.toml` installed to `hypha-ports/nmea_comms`. `hypha param validate` reports both TOMLs
  valid. The units file was not run by `hypha launch`.
- [ ] **Every blocker, gap, defect and documentation fault is reported. No blocker is open.** No
  blocker. Gaps and documentation items are reported below. Open items are under "not finished".

## Step 7: run on the bus

Each run used `HYPHA_DOMAIN=port_nmea_comms`, the node with its installed TOML (`config/`), started
from a python driver that owns a pseudo-terminal (`posix_openpt`-equivalent: `pty.openpty`). The
driver resets SIGINT to its default in the child: a node started from a non-interactive background
job inherits an ignored SIGINT, and then does not stop on Ctrl-C (finding "SIGINT ignored").

1. Start: done for both nodes; both log `Successfully connected` (serial) or `listening on port 29500`
   (socket).
2. Manifest: `hypha topic echo /nmea_serial_node/introspection` lists the configuration rows, the two
   topic rows and the endpoint types, matching the TOML.
3. `hypha topic list` while the serial node runs: `/nmea_sentence`, `/nmea_serial_node/introspection`,
   `/nmea_serial_node/state`.
4. No input: the serial node with `port = "/dev/nmea_missing_device"` logs `Could not open` and retries
   once per second; `hypha topic echo /nmea_serial_node/state` shows `state: 0` (INPUTS_USABLE), not
   WAITING. See finding "ApplicationNode state".
5. Input: the 12 sentences of `test/data/sample.nmea` written to the pseudo-terminal, with
   `hypha topic echo /nmea_sentence -p --count 12`: 12 rows, `header.seq` 0 to 11, the sentence text
   of each row equal to its line, `header.frame_id` `navsat`.
   Socket: the sample written over TCP to 127.0.0.1:29500 (a client that holds the connection open
   for 2 s, and one that closes at once): 12 rows each.
6. Silence: not applicable (no verdicts on an `ApplicationNode`).
7. Comparison with the ROS node: **not done**. ROS 1 is not installed on this host, so no golden
   output was recorded. The 12-sentence replay (item 5) is the only comparison; its expected values
   are the lines of the sample file.
8. Negative start checks, with the real binary: text in a number (`baud = "115200"`) exits 78 with
   `node failed in application construction: ... parameter 'baud' ...`; a second argument exits 2;
   a missing `[ports.*]` table exits 78 (ctest `*_startup_noports`); a missing file and a malformed
   file exit 78 (ctest `*_startup_missing`, `*_startup_malformed`).
9. Ctrl-C: `SIGINT` to a node with the default disposition exits 0 (both nodes, ~0.2 s and ~1 s).

## Tests

`scripts/build.sh nmea_comms` (`HYPHA_DOMAIN=port_nmea_comms` exported):

```text
100% tests passed, 0 tests failed out of 14
```

| ctest entry | Test | Checks |
|---|---|---|
| `nmea_socket_rx` | `NMEASocketTest.basic_rx_test` | upstream; one sentence in, one message, text `$JUST,a,test*00` |
| `nmea_socket_multi_rx` | `NMEASocketTest.multi_rx_test` | upstream; 5 clients x 10 sentences, 50 messages |
| `nmea_socket_tx` | `NMEASocketTest.basic_tx_test` | upstream; a published sentence reaches the client |
| `nmea_socket_replay` | `NMEASocketTest.replay_count_and_order` | sample.nmea over TCP: 12 messages in order, each starting with its line |
| `nmea_socket_replay_text` | `NMEASocketTest.replayed_sentence_is_the_sentence_alone` | the same, each message equal to its line |
| `nmea_serial_replay` | `NMEASerialTest.replay_count_and_order` | sample.nmea through a pty: 12 messages in order |
| `nmea_serial_replay_text` | `NMEASerialTest.replayed_sentence_is_the_sentence_alone` | the same, each message equal to its line |
| `nmea_serial_tx` | `NMEASerialTest.tx_reaches_the_device` | a published sentence is written as `line + CRLF` to the pty |
| 6 x `*_startup_*` | `startup_exit_code.cmake`, exit 78 for missing, malformed and no-ports | guide section 10.10 level 2 |

The upstream serial behaviour (`ros::shutdown`, POLLHUP) is not covered by any test: a hangup on the
pty is not exercised. No test uses hardware.

## Findings

Titles begin with "ugly:" where hypha or the guide forced the shape.

[hypha GAP] ugly: per-connection subscriber becomes one subscriber and a registry of connections
Node:        nmea_socket_node, `src/socket_node.cpp` setup() and transmit(); `src/tx.cpp` tx_link_add, tx_link_remove, tx_msg_broadcast (upstream `src/rx.cpp:60-62`)
ROS 1 use:   each accepted client gets its own `nmea_sentence_out` subscriber, created on the client's reader thread, whose callback writes to that client's fd
hypha today: endpoints are created in `setup()` and nowhere else (guide section 10.2; cpp-api section 5)
Impact:      one subscriber for all clients. A fd list and its mutex, and a broadcast loop, are hand-written glue (`tx.cpp`, about 40 lines). The fd is removed under the lock before it is closed
Evidence:    ctest `nmea_socket_multi_rx`, `nmea_socket_tx` pass; `hypha topic echo` on a live socket delivered the 12 sample sentences
Proposal:    let a subscriber be created on a running node from another thread, or a per-connection handle for one topic

[hypha GAP] ugly: connection retry loop becomes one attempt per timer tick
Node:        nmea_serial_node, `src/serial_node.cpp` manage_connection (upstream `src/serial_node.cpp:37-115`, `while (ros::ok())` with `ros::Duration(1.0).sleep()`)
ROS 1 use:   the 1 s timer callback loops, opening the device and sleeping 1 s between attempts, until it opens
hypha today: "A callback runs in the run, on one thread. It must not block." (guide section 10.2). The timer is the period mechanism (cpp-api section 3). The guide has no example of a retry
Impact:      each tick makes one attempt; a failed open waits for the next tick, as before. The loop cannot stay in the callback
Evidence:    `hypha` run with `port = "/dev/nmea_missing_device"`: `Could not open` and `Retrying connection every 1 second` once per second in the node log
Proposal:    a documented retry example in guide section 10 (a timer with a backoff), so that the next port does not rediscover it

[hypha GAP] ugly: blocking device write inside a subscriber callback
Node:        nmea_serial_node and nmea_socket_node, `src/tx.cpp` tx_msg_callback (upstream `src/tx.cpp:37-82`, `poll(POLLOUT, 1000)` loop around `write`)
ROS 1 use:   the write runs on the roscpp callback thread and waits until the device accepts the bytes; a write attempt may wait up to 1 s
hypha today: a callback "must not block" (guide section 10.2). Section 6 says a blocking driver runs on a thread the application owns and hands over through a bounded queue; the hand-over is an example (`examples/sensor_pipeline`, `CloudHandover`), not an SDK type
Impact:      upstream's blocking write is kept. While a device refuses bytes, the run thread waits, and the timer and the other subscribers wait with it. No writer thread was added: that would be a hand-written queue, which section 8 forbids
Evidence:    code (`src/tx.cpp`). Not measured under a stalled device (no hardware). The burst runs (below) wrote with no write error logged
Proposal:    a bounded writer endpoint or a documented writer-thread pattern for an `ApplicationNode` subscription

[hypha GAP] no endpoint shutdown: a publisher or subscriber cannot be closed
Node:        both nodes, `src/rx.cpp` _thread_func (upstream `src/rx.cpp:89-90` and `:143-144`, `pub.shutdown(); sub.shutdown();`)
ROS 1 use: on a device hangup or end of stream, the connection's publisher and subscriber are shut down
hypha today: `publisher.h` and `subscriber.h` have no `shutdown`, `reset` or `close` (grep of `.sdk/include/hypha`)
Impact:      the topics stay advertised and subscribed for the life of the node. The port removes the connection from its registry instead (finding "per-connection subscriber")
Evidence:    grep above is empty; the node log shows `Device error/hangup.` and the node keeps running
Proposal:    `Subscriber::reset()` (stop delivering, release the callback) and `Publisher::close()`

[hypha GAP] an ApplicationNode state cannot show that its device is not connected
Node:        nmea_serial_node, `~/state` (published by `runNode`)
ROS 1 use:   none; the ROS node published no status, and the device state showed only in its log
hypha today: freshness and the node state are judged for cycle inputs only (cpp-api section 5.1; guide section 10.1). An `ApplicationNode` publishes `INPUTS_USABLE` (state 0) with no inputs judged; `WAITING` and `DEGRADED` need a cycle
Impact:      with the device absent, `~/state` reads healthy. The guide's section 6 says to publish an application readiness topic; the port adds none (that would be a new output of the node, not a port)
Evidence:    `hypha topic echo /nmea_serial_node/state` with a missing device: `state: 0`, while the log repeats `Could not open /dev/nmea_missing_device.`
Proposal:    a way for an `ApplicationNode` to report a supervised condition in `~/state`, or a node-level state that the application sets

[hypha GAP] no one-of constraint for a value from a short list
Node:        nmea_serial_node, constructor (`baud`)
ROS 1 use:   `baud` must be one of 9600, 19200, 38400, 57600, 115200 (the switch in `manage_connection`)
hypha today: `hypha/constraints.h` has `range`, `finite`, `positive`, `nonNegative`, `negative`, `nonPositive`, `nonempty`, and integer ranges; no set membership
Impact:      the port checks `range(9600, 115200)` at start. A value in the range but not in the list (for example 12345) passes the start check and fails at the first connection attempt: exit 70, not 78
Evidence:    `baud = 300` exits 78 (`must be in [9600, 115200]`); `baud = 12345` logs `Unsupported baud rate: 12345` and `application failed: unsupported baud rate 12345`, exit 70
Proposal:    `constraints::oneOf({9600, 19200, 38400, 57600, 115200})`

[hypha GAP] no bus tool reports how many samples a subscriber lost
Node:        tool `hypha topic echo` (the subscriber side of the burst runs; no node is at fault)
ROS 1 use:   none; `rostopic echo` does not count drops either
hypha today: the C++ subscriber counts `missingSequences()` and `metrics()` (cpp-api section 7; guide section 10.6). `hypha topic echo -p` and `hypha topic hz` print the rows or the rate only
Impact:      the loss in a burst had to be read from gaps in `header.seq`. `hypha topic echo` received 3 662 of 10 000 serial frames (queue depth 32): 6 338 not received, 29 before its subscription and 6 309 as gaps
Evidence:    `perf_serial_burst.echo.csv`: sequences 29 to 9999 with 6 309 gaps; the publisher's last sequence is 9999 and no publish was refused
Proposal:    a `lost` count per topic in `hypha topic echo` and `hypha topic hz`

[hypha DOCS] SIGINT stays ignored when a node starts with it ignored
Node:        any `runNode` node; observed with `nmea_serial_node` and `nmea_socket_node`
ROS 1 use:   Ctrl-C stops a roslaunch node
hypha today: guide Step 7 item 9 says `Ctrl-C` stops the node. No page says what a node does with an inherited ignored SIGINT
Impact:      a node started by a script in the background does not stop on SIGINT; the first runs of this port waited 10 s until the device closed
Evidence:    in a background job, `signal.getsignal(signal.SIGINT)` is 1 (SIG_IGN); the node then ran on and did not exit on `kill -INT`. With the child's SIGINT set to default, it exits 0 in about 0.2 s
Proposal:    document the inherited SIG_IGN in `execution-model.md` or the tools page; or have `runNode` reset SIGINT to default

[hypha DOCS] the `ros::shutdown()` mapping is in section 10.4 only, not in the section 4 map
Node:        `src/rx.cpp`, `src/tx.cpp`, `src/serial_node.cpp`, `src/socket_node.cpp`
ROS 1 use:   `ros::shutdown()` is called on a device error; roslaunch then exits the node with status 0
hypha today: section 10.4 maps `ros::shutdown()` to `requestStop()` and says "For a failure, `failRun(reason)`". Section 4's map has no `ros::shutdown()` row
Impact:      the choice between `requestStop` and `failRun` was made from the text of section 10.4 and the `failRun` contract (exit 70, restarted by `hypha launch`); section 4, the map a porter reads first, has no row for it
Evidence:    `ports/nmea_comms` uses `failRun` for every device failure; `grep -rn requestStop ports/nmea_comms` is empty
Proposal:    add the `ros::shutdown()` row to section 4 with the failure and clean-stop cases

## Performance

Method. The device side is a python driver that owns the master end of a pseudo-terminal, or a TCP
client. The bus is observed with `hypha topic echo /nmea_sentence -p` (per message: the framework
send stamp `%time` and `header.seq`) and `hypha topic hz /nmea_sentence`. The node's CPU and resident
memory come from `ps` (`%cpu`, `rss`, `time`) sampled during the run; the CPU share is the change in
`ps` cumulative CPU time over the run. The input-to-output time is the output row's `%time` minus the
device side's `time.time_ns()` taken before the write of that sentence (both UTC nanoseconds; the
clocks agree to the second). Scripts and raw outputs are in the scratchpad `bus/` folder (not in the
repository). The node was not modified for measurement.

Limits. The write time is the time of the write call, not the time the node read the bytes. The
echo tool is itself a subscriber with a queue of 32; under a burst it drops frames, so burst loss is
a property of the consumer, and the node's own loss is taken from its publisher sequence and the
absence of publish refusals. The sentence rate under a burst is the publish timeline of the frames
that arrived, bounded by the first and last delivered sequence numbers.

**Serial, paced** (200 sentences, one every 50 ms; 20 per second):

| | |
|---|---|
| Input rate | 20 sentences/s (one per 50 ms) |
| Output rate | `hypha topic hz /nmea_sentence --window 1000`: 19.985 Hz average |
| Input to output | median 0.11 ms, p95 0.51 ms, worst 6.10 ms (200 pairs, `%time` minus write time) |
| Node CPU share | 0.2 % over 9.98 s (`ps` time 0.02 s); `ps` %cpu max 0.1 |
| Node RSS | 3.5 to 6.2 MB (`ps`) |
| Lost | node: 0 (publisher sequence 0 to 199, no refusals). Consumer: 0 (200 rows, no sequence gap) |

**Serial, burst** (the device side writes the 10 000 sentences, 670 000 bytes, as fast as the pseudo-terminal accepts them):

| | |
|---|---|
| Sentences sent | 10 000 in 0.122 s of device writes |
| Node sustained rate | the frames from sequence 29 to 9999 (9 970 publishes) went out in 119.2 ms: about 84 000 sentences/s |
| Node CPU share | 0.04 s of CPU over the run, about 0.1 % of a 40 s window; `ps` %cpu max 1.9 during the burst |
| Node RSS | 3.0 to 10.2 MB |
| Lost at the node | 0: the publisher's last sequence is 9999; no `sentence not sent` line in the node log |
| Lost at the consumer | 6 338 of 10 000: 29 before the echo subscribed, 6 309 as sequence gaps (queue depth 32) |

**Socket, burst** (one TCP client sends the 670 000 bytes in one `sendall`, which returned in 0.004 s):

| | |
|---|---|
| Node sustained rate | the frames from sequence 1 778 to 9 999 (8 221 publishes) went out in 12.86 ms: about 640 000 sentences/s (an earlier run, on the build before the failure change: about 980 000/s) |
| Node CPU | 0.02 s of CPU over the run |
| Node RSS | 2.2 to 4.3 MB |
| Lost at the node | 0: the publisher's last sequence is 9 999; no refusals |
| Lost at the consumer | 9 594 of 10 000: 1 778 before the echo subscribed, 7 816 as sequence gaps |

The rates vary between runs because the wall-clock span of the delivered frames depends on how the
consumer started. Treat them as the order of magnitude: the node published 10 000 sentences in
about 0.1 s on the pseudo-terminal and in about 13 ms over TCP on this host (the host was shared with
other builds during the runs).

**Input-to-output time, burst.** Not measured as a per-sentence figure: in a burst the sentence waits in the
pseudo-terminal buffer for the node, so the figure is the queue, not the node's latency. The paced run
is the input-to-output figure.

**Not measured.** The device's own latency, a stalled device, and the socket paced run. No tool gives a
per-sentence input time at the node; the figure above comes from the device side's clock, as stated.

## Not finished

- The `tee.launch` wiring (serial output to the socket's input and the socket's input to the TCP
  clients) is not ported. It needs a second socket TOML with the `/navsat/...` topics. The launch
  units file `launch/nmea_comms.toml` describes the two default nodes only.
- Step 7 item 7: no ROS 1 run, no golden output, no comparison.
- Behaviour with real hardware, and a device that stops accepting bytes (finding "blocking device write").
- The response when no device is connected: sentences on `nmea_sentence_out` are dropped (as the ROS node
  did, by having no subscriber). This is the one missing-input response in the port, and the user
  has not approved it.
- The `hypha launch` unit file was not run; the TOMLs pass `hypha param validate`.
- The upstream sign-compare warning (`src/rx.cpp:144`, `strnlen(...) != retval`) is kept as upstream
  wrote it; it is the only compiler warning of the port.
- `scripts/measure.sh --write` was not run, as the brief says.
- Upstream's `CHANGELOG` and `README` are not ported.
