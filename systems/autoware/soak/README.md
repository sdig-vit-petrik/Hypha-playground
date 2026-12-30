# The soak run

The localization and the perception of the stack, run without a recording for as long as you want, with one verdict at the end: 29 processes, a lidar the
size of a Hesai OT128, three cameras with a YOLOX each, and no GPU.

```
soak_simulator ── GNSS/INS, IMU, twist ──▶ localization (5 nodes) ──────── pose ───┐
      │                                                                            │
soak_lidar ────── cloud ─────────────────▶ perception (7 nodes) ───────── tracks ──┤
      │                                        └─ clusters ─▶ fusion ── clusters ──┤
soak_cameras ──── 3 x JPEG ──▶ 3 x (decompress, rectify, YOLOX, resize) ─▶ ROIs ───┤
      │                                                                            │
      └────────── the true pose and objects ───────────────────────────────────────┴─▶ soak_probe ──▶ soak.py ──▶ report.md
```

- `simulator/`: three nodes that send the sensors of a vehicle that drives round a block of a city for ever, and the truth. Where everything is follows
  from the clock of the host alone. So nothing drifts or grows, and the three show the same world without a message between them.
- `monitor/`: `soak.py` starts the processes of `nodes.txt`, samples them once a minute and judges the data. `soak_probe` reads the bus.
- The run is on the clock of the host. It is meant for the vehicle build of Hypha, which has no simulated time and no replay.

## The two scenes

| | `config/city.toml` | `config/open_road.toml` |
|---|---|---|
| road | 650 m round a block, 4 corners, 2 cross streets, slopes of up to 3 %, kerbs | 530 m, flat |
| beside it | house fronts, trees, posts, 94 parked cars | 13 fixtures |
| moving | 10 vehicles on the road, 24 out of the cross streets, 6 cyclists, 64 people | 8 vehicles |
| repeats | after 4 laps, 10 minutes | after 1 lap, 90 s |

The parameter files of the three processes (`simulator/config/soak_*.toml`) include the city, and the limits are for it. For the lighter open road,
change the `include` line in copies of all three, and name the copies in a copy of `nodes.txt`.

The city is made to be hard on the clustering and the tracker: things hide each other, people walk in pairs and stand beside posts and parked cars, and
the traffic closes up and all but stops before each corner. The stack has no classifier, so a person is a small thing to find and follow, and no more.

Not everything true gets a track, and that is no fault of the run. The stack finds nearly every vehicle within 30 m. It loses many beyond 60 m, where few
points hit them, and people and cyclists within a metre of something else, which the clustering takes for one thing. It also gives a long vehicle a second track now and
then. In one round of the city, 3.5 % of the sightings of a vehicle have no track, 14 % of those of a cyclist and 14 % of those of a person, and there are
4.0 tracks a cloud too many. These figures move by less than half a percentage point, and the last by 0.1, from round to round. The limits are about 1.4
times the worst round. They belong to this lidar: one with fewer points loses more objects and gives fewer tracks too many.

## The load

| sensor | what it sends | parameters |
|---|---|---|
| lidar | 128 channels x 2700 steps over 40 degrees at 10 Hz, as many rays as the OT128 has points (3.456 million a second) | `soak_lidar.toml` |
| cameras | 3 x 1280 x 720 at 2 Hz, JPEG | `soak_cameras.toml` |

On an Apple M1 Pro (Linux in Docker, 10 cores) the run takes 1.7 cores, over the last 40 minutes of an hour with rendered pictures (below). No
embedded target was measured yet. In percent of one core:

| part | cost |
|---|---|
| 3 x YOLOX-tiny | 111 |
| lidar perception, 7 nodes | 39 |
| simulator, 3 nodes | 8 |
| the other camera nodes and the fusion | 11 |
| localization, 5 nodes | 4 |
| probe and `soak.py` | 1 |

With drawn pictures the simulator takes 20 and not 8, because `soak_cameras` draws them. A run of 2 minutes with them took 2.3 cores in all, on 8 cores.

`camera.rate_hz` sets the load. A detector has to be done with a picture before the next one comes, or pictures are lost and the run fails. Raise it while
the target has cores left: 2.5, 5 or 10, so that whole tenths of a second lie between the pictures and each has a cloud of its own instant. For less, take
1.25, because the nodes take an input for silent after 1 s. `min_rate_hz` and `max_p99_ms` of the three `rois_*` in the limits belong to the rate.

OpenCV gives each detector a thread for each core of the host. `OPENCV_FOR_THREADS_NUM` in the environment of `soak.py` sets another number.

The fusion runs beside the tracker, which does not take its clusters.

## The pictures

`soak_cameras` draws its pictures itself, as plain shapes, from the boxes that the lidar hits. YOLOX finds some of the vehicles in them and none of the
people. It is enough to load the stack, and needs nothing else.

`simulator/render/` makes better ones of the same scene from the same places: a textured city with sun and shadows, made with three.js. In 36 of them YOLOX
found 89 vehicles, 31 people and 5 cyclists, and in the drawn pictures of the same moments 26 vehicles and nobody else. The city repeats, so the pictures of
one round are enough for a run of any length. In both kinds the ROIs are work for the fusion and no measure of the detector.

Render them once, on a computer with a GPU and Chrome. It takes 4 minutes on an Apple M1 Pro, for 3600 pictures of 0.7 GB in all. The scene comes from a
tool of the normal build, which macOS has too; `./test.sh autoware` leaves it in `build/`:

```
python3 systems/autoware/soak/simulator/render/render.py --out <folder> --scene-tool build/autoware/soak/simulator/autoware_soak_scene
```

Copy the folder to the host of the run, which needs neither the GPU nor Chrome. There, take a node list with the other parameter file of the cameras:

```
sed s/soak_cameras.toml/soak_cameras_rendered.toml/ systems/autoware/soak/nodes.txt > nodes-rendered.txt
export SOAK_PICTURES=<folder>                         # an absolute path
```

The folder says which scene, cameras and rate it is for. After a change of `city.toml`, of the cameras or of `rate_hz`, `soak_cameras` refuses to start until
the pictures are rendered again.

## Build it

With `<hypha>` a checkout of Hypha at the commit of `HYPHA_COMMIT`, from the root of this repository, on Linux:

```
cmake -S <hypha> -B build/hypha-vehicle -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$PWD/build/sdk-vehicle \
  -DHYPHA_VEHICLE=ON -DHYPHA_BUILD_TESTS=OFF -DHYPHA_BUILD_EXAMPLES=OFF
cmake --build build/hypha-vehicle --parallel 4 && cmake --install build/hypha-vehicle
cmake -S systems/autoware/soak -B build/soak -DCMAKE_PREFIX_PATH=$PWD/build/sdk-vehicle -DCMAKE_BUILD_TYPE=Release
cmake --build build/soak --parallel 4                 # 22 executables in build/soak/bin
```

The tests of the simulator and of the probe are part of `./test.sh autoware`. Those of `soak.py` run with `scripts/test-all.sh compare-autoware`.

## Run it

From the root of a whole checkout: the configurations include those of `ports/`, and `soak.py` uses `compare/autoware`. The weights of YOLOX come with
`scripts/fetch-vendor.sh`, once, into `.upstream/` of that checkout.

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
- Have 2 GB free in `/dev/shm`: the run holds about 1 GB there, and `hypha foxglove` with every topic open took 1.6 GB more.

## Watch it in Foxglove

```
HYPHA_DOMAIN=soak hypha foxglove          # ws://<host>:8765; -a 127.0.0.1 for this host alone
```

Connect Foxglove to it and import `systems/autoware/launch/foxglove_layout.json`. Its tab **Soak** has the vehicle (`base_link`, with a box around it), the
cloud by height, the tracks in cyan and the true objects as boxes: vehicles green, cyclists yellow, people magenta, the rest grey. Beside it are the
view from above with the trail of the EKF, and its speed against the true one. The tab **Perception** has the three cameras with the ROIs.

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

The first 10 minutes are the warm-up.

A leak shows only when the run is long enough: about 29 MiB a day in one hour, 1 MiB a day in a day, 0.25 MiB a day in a week. The report has the figure
for each process.

### Memory

What is judged is the private memory of a process, and that is more than what the node uses. Two things in it are no leak:

- glibc keeps freed blocks, and raises by itself the size up to which it does. In one hour the fusion used 3.5 MiB all the time, while the free memory
  that glibc held for it grew from 10 to 34 MiB. `MALLOC_MMAP_THRESHOLD_` in `nodes.txt` fixes that size, so a larger block goes back to the system at
  once. The three nodes that hold or copy clouds have it, at no measurable cost. YOLOX does not: with it, it took 15 to 29 % more CPU in a run of 6 minutes.
- The ground filter keeps the room of the fullest cloud that each cell of its grid has seen. It grew by 4 MiB from the 10th to the 60th minute, by less
  and less. Its limits under `processes` allow for that, so a leak in it shows in a week from about 1.2 MiB a day.

When another node grows, run it with that variable first. Growth that is gone then was glibc's, and growth that stays is the node's.

## What it does not check

- The content of the grid map, the clusters, the ROIs and the obstacle cloud: they have no truth here, and only their rate, gaps and latency are judged.
- The temperature and the clock rate of the CPU are recorded, and never fail a run.
- The drivers: the simulator sends what the Applanix client and the drivers of the lidar and the cameras would.
