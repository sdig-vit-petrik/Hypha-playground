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
