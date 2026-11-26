# Brief for a port agent

You port one ROS 1 package to Hypha by a written procedure and report every place the
procedure or the framework failed you. The report is as important as the port.

## Where things are

- This repository is your only writable place. Read `README.md`; `ports/hello_cycle/` is
  the shape of a port that is known to build (CMakeLists, TOML, test).
- Upstream source: clone it into `.upstream/<port>` (git-ignored, read-only after the clone).
  Use the newest ROS 1 branch (code includes `<ros/ros.h>`, `package.xml` uses catkin).
- Hypha checkout, read-only: `../Hypha`. Docs in `../Hypha/docs/`; the procedure is
  `ros1-migration-guide.md`, and it names the other pages to read. Reference examples:
  `../Hypha/examples/scan_cycle` and `examples/sensor_pipeline`.
- Installed SDK: `.sdk/` (headers `.sdk/include`, tools `.sdk/bin`). Confirm every Hypha
  API name in the installed headers before you use it. Do not guess.
- Never write under `../Hypha` or `.upstream`. Do not commit or push. No path into the
  Hypha source tree appears in a port's files.
- `.batch1/` holds earlier attempts. Do not open it: the port must come from the guide.
- Other agents port other packages at the same time. Export `HYPHA_DOMAIN=port_<port>` in
  every command that runs a node, a test or a Hypha tool, and only ever run
  `.sdk/bin/hypha clean` with that variable set. Build only with
  `scripts/build.sh <port>`. Do not run `scripts/measure.sh --write`; do not touch another
  port's files.

## The task

1. **Upstream facts.** Record in `ports/<port>/UPSTREAM.md`: URL, branch, commit, the files
   taken, and the licence as fact (LICENSE file, `package.xml` tag, file headers; say so
   when they disagree).
2. **Port** the named nodes into `ports/<port>/`, following `ros1-migration-guide.md` step
   by step, each step's check before the next. The guide decides the target
   (`hypha::CycleNode`, `hypha::Cycle`, or a plain `hypha::Node` by its section 10): write
   down which rule decided. Copy the upstream files you keep and make only the edits the
   guide allows (sections 2.1 and 5): logic, formatting, comments and licence headers stay.
3. **Tests.** Re-express every upstream test of the nodes in scope as a Hypha test with the
   same values and expected results (guide Step 6). Add the stale and never-arrived input
   tests of the guide's section 9. Register them with ctest.
4. **Run on the bus** (guide Step 7) with the tools in `.sdk/bin`; record the results.
5. **Measure it.** A port that works but is slow is not done. With the node running under
   its real input rate (or the highest rate the test source reaches), record in the report,
   under a heading **Performance**: the output rate against the input rate; the time from
   an input sample to the output it causes (median and worst seen); the node's CPU share
   and resident memory (`ps`); samples lost or refused (the node's `~/state` and
   `hypha top`). Use the Hypha tools for each number and name the command. Where no tool
   gives a number (for example the input-to-output time of one node), say so as a finding:
   do not write your own instrumentation into the node.

## The result must be beautiful

The port is read by engineers who care how code looks. A port that builds but reads as ROS
code with the calls swapped is not done. Aim for the node a careful Hypha engineer would
have written from scratch around the same algorithm:

- The node file shows the node at a glance: its ports, its parameters, one short step.
  `main` is one call.
- Where upstream wove logic into glue classes (subscriber handles, callback objects,
  parameter helpers), drop the glue class and keep the logic: the expressions, their
  order, their comments. The algorithm files stay untouched; the glue does not have to
  survive in shape. This is the one place this brief overrides the guide's small-diff rule.
- No dead code, no commented-out upstream lines, no `boost` where the standard library has
  the same thing in a glue file, no value stated twice in the TOML.
- One name for one thing, the same in code, TOML and report.

When the guide or Hypha forces something ugly (boilerplate, a duplicate, a cast, a
workaround shape), write it the plain way it demands and report it as a finding titled
"ugly:". Ugliness you were forced into is the most useful thing you can report.

Hard rules (guide section 8):

- No shim and no workaround. Do not write your own replacement for something Hypha lacks
  (a diagnostics publisher, a TF buffer, an age check beside the framework's, a parameter
  loader, fake ROS headers). What the guide itself tells you to write by hand (for
  example matching `header.stamp` in the step) is allowed: write it, and report it as
  "ugly:" when it is. Stop that part, leave one comment in the code
  that names the report entry, and finish everything the gap does not touch.
- Do not change logic. A logic change you think is necessary is a report entry.
- You cannot ask anyone. Where the guide's section 7 says stop and ask, write a report
  entry; for a missing or stale input with no upstream rule choose no output, and say so.
- A third-party library the logic needs (Eigen, yaml-cpp, ...) is found with
  `find_package`; when it is not installed, say so and do not install it.

## What to write

- `ports/<port>/METRICS` (`KEY=VALUE`): `upstream_lines` (`wc -l` of the upstream C++ files
  in scope), `glue_removed` (upstream lines deleted), `glue_added` (new non-test source,
  CMake and TOML lines), `logic_changed` (lines changed in logic beyond the guide's
  section 5; should be 0), `agent_model`. Compute them with `diff` and say how.
- `reports/<port>.md`: a **Decisions** list (target type and the rule; one line per
  upstream subscriber, publisher, timer, service and parameter with what it became), the
  guide's section 9 checklist with evidence for each box, then the findings. Each finding
  in exactly this form, the first line starting with `[hypha `:

```text
[hypha BLOCKER | GAP | DEFECT | DOCS] <one-line title>
Node:        <node and file:line where it occurred>
ROS 1 use:   <the ROS feature or behaviour the node needs>
hypha today: <what hypha offers, with the doc section or header>
Impact:      <what the migration cannot do, or what it had to do instead>
Evidence:    <command, test or output; for a DEFECT the expected and the actual result>
Proposal:    <optional>
```

Write a finding each time: a doc page describes something the installed headers do not
have; you needed an explanation the docs lack and found it only in headers or examples; you
tried what the docs suggested and it failed (give the exact error); the guide's rules
contradict each other or do not cover this node; a Hypha feature is missing. Include your
wrong attempts: "I guessed X, got error Y, the answer Z was only in file W" is what is
wanted. Reproduce a DEFECT again after `hypha clean`. Your own mistakes with no cause in
the docs are not findings.

## Done means

- `scripts/build.sh <port>` exits 0; paste its ctest summary. With an open blocker, the
  rest still builds and its tests pass.
- `grep -rnE '#include <ros/|ros::|catkin' ports/<port> --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'`
  is empty, or a blocker entry explains each remaining line.

## Final answer

Plain facts: the target type and why; the ctest summary lines; the grep output; the METRICS
values; the title of every finding; every checklist box left open and why; what is not
finished. Say plainly what failed or was skipped. Claim no check you did not run.
