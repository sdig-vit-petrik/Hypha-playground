# The soak run

The localization and the lidar perception of the stack, run without a recording for as long as you want, with one verdict at the end. The cameras are
left out: YOLOX on the CPU is too slow for real time.

```
soak_simulator ── GNSS/INS, IMU, twist ──▶ localization (6 nodes) ── pose ──┐
      │ └──────── cloud ────────────────▶ perception (6 nodes) ── tracks ───┤
      └────────── the true pose and objects ────────────────────────────────┴─▶ soak_probe ──▶ soak.py ──▶ report.md
```

- `simulator/`: a node that sends the sensors of a vehicle that drives round a block of a city for ever, and the truth. Every value is a formula of the
  time, so nothing drifts or grows.
- `monitor/`: `soak.py` starts the processes of `nodes.txt`, samples them once a minute and judges the data. `soak_probe` reads the bus.
- The run is on the clock of the host. It is meant for the vehicle build of Hypha, which has no simulated time and no replay.

## The two scenes

| | `config/city.toml` | `config/soak_simulator.toml` |
|---|---|---|
| road | 650 m round a block, 4 corners, 2 cross streets, slopes of up to 3 %, kerbs | 530 m, flat |
| beside it | house fronts, trees, posts, 94 parked cars | 13 fixtures |
| moving | 10 vehicles on the road, 24 out of the cross streets, 6 cyclists, 64 people | 8 vehicles |
| a cloud | about 92000 points, 71 true objects | about 82000 points |
| repeats | after 4 laps, 10 minutes | after 1 lap, 90 s |

`nodes.txt` names the city, and the limits are for it. For the lighter open road, name `soak_simulator.toml` in a copy of `nodes.txt`.

The city is made to be hard on the clustering and the tracker: things hide each other, people walk in pairs and stand beside posts and parked cars, and
the traffic closes up and all but stops before each corner. The stack has no classifier, so a person is a small thing to find and follow, and no more.

Not everything true gets a track, and that is no fault of the run. The stack finds nearly every vehicle within 30 m. It loses many beyond 60 m, where few
points hit them, and people and cyclists within a metre of something else, which the clustering takes for one thing. It also gives a long vehicle a second track now and
then. In one round of the city, 8.5 % of the sightings of a vehicle have no track, 21 % of those of a cyclist and 15 % of those of a person, and there are
2.9 tracks a cloud too many. These figures move by less than half a percentage point from round to round, so the limits can sit close above them.

## Build it

With `<hypha>` a checkout of Hypha at the commit of `HYPHA_COMMIT`, from the root of this repository, on Linux:

```
cmake -S <hypha> -B build/hypha-vehicle -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$PWD/build/sdk-vehicle \
  -DHYPHA_VEHICLE=ON -DHYPHA_BUILD_TESTS=OFF -DHYPHA_BUILD_EXAMPLES=OFF
cmake --build build/hypha-vehicle --parallel 4 && cmake --install build/hypha-vehicle
cmake -S systems/autoware/soak -B build/soak -DCMAKE_PREFIX_PATH=$PWD/build/sdk-vehicle -DCMAKE_BUILD_TYPE=Release
cmake --build build/soak --parallel 4                 # 14 executables in build/soak/bin
```

The tests of the simulator and of the probe are part of `./test.sh autoware`. Those of `soak.py` run with `scripts/test-all.sh compare-autoware`.

## Run it

From the root of a whole checkout: the configurations include those of `ports/`, and `soak.py` uses `compare/autoware`.

```
export PATH=$PWD/build/soak/bin:$PATH HYPHA_DOMAIN=soak
nohup python3 systems/autoware/soak/monitor/soak.py run --nodes systems/autoware/soak/nodes.txt \
  --limits systems/autoware/soak/monitor/config/limits.json --out soak-1h --duration 1h > soak-1h.log 2>&1 &
python3 systems/autoware/soak/monitor/soak.py report soak-1h      # at any time: what the data says so far
```

Exit code 0 is a complete run that met every limit, 1 any other verdict, 2 a run that was refused before it started. `--out` is a new directory; a week
writes about 30 MB there, and at most 20 MB of logs. `SIGTERM` to `soak.py` stops the run early, and the report then says that it is incomplete.

Until the run has reached its end, the report says FAIL with the reason `incomplete`. The other reasons show whether something is wrong. In the warm-up
there is nothing to judge yet, and it says that data is missing.

Before the start:

- Let the clock of the host synchronise first, and see that it is slewed and not stepped afterwards. The nodes stamp with the wall clock: a step of more
  than 0.1 s fails the run.
- Fix the CPU frequency governor (`performance`), and run nothing else heavy. A busy host shows in the report as `host` trouble.
- Have 1 GB free in `/dev/shm`: the run holds about 445 MiB there.

## Watch it in Foxglove

```
HYPHA_DOMAIN=soak hypha foxglove          # ws://<host>:8765; -a 127.0.0.1 for this host alone
```

Connect Foxglove to it and import `systems/autoware/launch/foxglove_layout.json`. Its tab **Soak** has the vehicle (`base_link`, with a box around it), the
cloud by height, the tracks in cyan and the true objects as boxes: vehicles green, cyclists yellow, people magenta, the rest grey. Beside it are the
view from above with the trail of the EKF, and its speed against the true one.

- With the Hypha of `HYPHA_COMMIT` the vehicle stands still in the view, because `hypha foxglove` promises the viewer a time that it sends only when
  there is a `/clock` (https://github.com/sdig-vit-petrik/Hypha/issues/975). The data itself arrives.
- The vehicle build has no `hypha` tool. Take it from a normal build of the same commit of Hypha.
- Without `-a` it listens on every network of the host, and asks for no login.
- Watch a run of its own, not the one that sets the limits or the week: a viewer that is connected takes CPU and network.

## The limits

`monitor/config/limits.json` holds starting values, and says so (`calibrated: false`). To set them for a target:

1. Run one hour on the target.
2. Change a copy of the limits, and judge the same data with it: `soak.py report soak-1h --limits <copy>`.
3. Set `calibrated` to true in the copy, and give it to the week.

What each limit means is at the top of `monitor/judge.py`. A run fails for:

- a process that exits, hangs or restarts, a log line at ERROR, a `~/state` that is not usable
- a lost, refused or undecodable input
- an output that is silent, slow, or later than at the start
- memory, threads, open files or CPU that grow
- a pose or tracks that are away from the truth
- a hole in the data, or an early end

The first 10 minutes are the warm-up. Memory rises there: the ground filter keeps the room of the fullest cloud that each cell of its grid has seen.

A leak shows only when the run is long enough: about 29 MiB a day in one hour, 1 MiB a day in a day, 0.25 MiB a day in a week. The report has the figure
for each process.

## What it does not check

- The content of the grid map, the clusters and the obstacle cloud: they have no truth, and only their rate, gaps and latency are judged.
- The temperature and the clock rate of the CPU are recorded, and never fail a run.
- The drivers: the simulator sends what the Applanix client and the lidar driver would.
