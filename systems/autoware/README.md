# systems/autoware

The Autoware stack of the ports on the Isuzu bags, with no shim: the perception chain (to the tracks) and the localization chain, the launch of them, and
the McapReplay regression tests of both over a slice of the bag.

```
bag ── /sensing/lidar/concatenated/pointcloud ─▶ crop box ─▶ ground filter ─▶ voxel grid based euclidean cluster ─▶ shape estimation ─▶ feature remover ─▶ multi object tracker ─▶ tracks (id, shape, pose, velocity)
                                                                                                                                                              ▲ /tf (map, base_link) from the EKF
bag ── /sensing/lidar/concatenated/pointcloud ──────────────────────────────────────────┐
                              ground filter ── /perception/obstacle_segmentation/pointcloud ─▶ occupancy grid map ─▶ /perception/occupancy_grid_map/map (nav_msgs/OccupancyGrid in the map, 150 m, 0.5 m)
map_projection_loader ── /map/map_projector_info ─┐
bag ── /lvx_client/gsof/* ─▶ lvx_client ─ fix, orientation ─▶ gnss_poser ─▶ isuzu_initializer ── initialpose ─────────┐
        (Applanix driver)    └─ twist (INS speed) ─▶ gyro_odometer ◀─ IMU ─────────────────────────────────────────┴─▶ ekf_localizer ─▶ kinematic_state, /tf
```

The nodes are the ports (`autoware_crop_box_filter`, `autoware_ground_filter`, `autoware_euclidean_cluster`, `autoware_shape_estimation`,
`autoware_detected_object_feature_remover`, `autoware_multi_object_tracker`, `autoware_probabilistic_occupancy_grid_map`, `autoware_map_projection_loader`, `applanix_driver`, `autoware_gnss_poser`, `autoware_gyro_odometer`, `autoware_ekf_localizer`):

- The map projection is `config/map_projector_info.yaml` (no map comes with the bags: a local Cartesian frame about the first fix of the route),
  loaded and latched by the loader.
- The Applanix driver makes the fix, the orientation of the INS and the twist (the INS speed: the bags hold no velocity report of the vehicle)
  from the bag's recorded GSOF records, on the clock of the bag, as the driver does from the live stream. Its fix is in `gnss_ins_link`
  (the driver's default frame `POS_REF` is not on the transform tree), and the poser takes the orientation of the INS
  (`use_gnss_ins_orientation`).

`app/` has one node of the system's own, `autoware_isuzu_initializer`: upstream starts the EKF with the pose initializer, which needs the API of
Autoware, a map for the height and a scan matcher. The first pose of the poser is the initial pose. The EKF is activated by its service, which
the launch calls after each start of the EKF.

## The cameras

The three cameras of the bag (`/lucid_vision/camera_{0,1,2}`: top, left and right, 720 x 465 `bgr8`, 14 Hz, with their `camera_info`) have a chain of ports each:
`autoware_image_transport_decompressor` (JPEG back to raw), `image_proc`'s rectify (the lens distortion of the camera info), the detector `autoware_yolox` (YOLOX-tiny, the
official COCO weights, on the CPU, on the rectified image) and `image_proc`'s resize (half size, the camera info scaled with it: the picture for the viewers). Each stage
writes its image into a loan of its output: no pixel is copied but by the decoder. The ROIs of the three detectors and the clusters of the lidar go into
`autoware_roi_cluster_fusion`, between the clustering and the shape estimation: a cluster that a ROI labels (a vehicle, a person) goes on with the label, the others are dropped
(upstream's `remove_unknown`).

```
bag ── camera_N/raw_image/compressed ─▶ decompressor ─▶ rectify ─▶ YOLOX ── ROIs ─┐
                                                         └─▶ resize (half size, for Foxglove)  │
voxel grid based euclidean cluster ── clusters ─────────────────────────────────────────▶ roi cluster fusion ─▶ shape estimation ─▶ ...
```

The bag holds the images raw and in the frame `camera_*/camera_link`; `fixtures/make_camera_slice.py` cuts them as JPEG `CompressedImage` (quality 90: what a camera link sends,
so the decompressor has something to decompress) in `camera_*/camera_optical_link`, the optical frame that the projection needs and that the `tf_static` of the bag has.
`fixtures/isuzu_slice.mcap` holds the cameras of its first 0.5 s (20 frames, 1.5 MB); the whole route needs the 18 s of the cameras merged into `isuzu-localization.mcap`
(the tool's header says how) and `ISUZU_INPUT` naming the result.

**The scene.** The cameras of these bags look at a park (grass, trees, a path; the frames of all three cameras of bags 1 and 4): there is no vehicle in them, and
YOLOX finds no ROI. So on this data the fusion drops every cluster, and the tracker has nothing: `autoware_perception_replay_test` checks that, and checks the labelling on a street
instead (the test image of the detector's port, with real weights: the white truck's ROI labels a cluster made behind it, the shape estimation fits it a bounding box,
the cluster beside it is dropped). Launch with the cameras and the fusion to stress the stack; the tracks of a park are empty.

## What the cameras cost

The whole stack (28 units: the three camera chains with a YOLOX each, the clustering and the rest of the perception, the localization) on the 17.8 s of the route bag with the three
cameras merged in (the route's cameras: 243 to 251 frames each, 14 Hz), on an Apple M1 Pro (10 cores), in the lockstep of the player, release build, OpenCV 5.1, twice:

| | |
|---|---|
| the bag, 17.84 s | played in 36.8 s and 36.3 s: **0.48x and 0.49x** of real time (the slowest node sets the pace: the lockstep waits for it) |
| the three cameras | 5.1 Hz each at that pace (14 Hz recorded), 243 + 243 + 251 JPEG frames in, the same number of ROI messages out |
| a camera frame to its ROIs (the compressed image to the detector's output, from the send stamps of `hypha topic delay`) | median 40 ms, p99 61 ms (decompress, rectify, YOLOX-tiny 416 x 416 on the CPU; the detector's own 34 ms median) |
| rectified image to the resized one | 0.2 ms median |
| the cloud to its clusters (crop box, ground filter, clustering) | median 23 ms, p99 33 ms |
| the clusters to the fused clusters | median 68 ms, p99 209 ms: the group waits for the ROIs of the three cameras (the timeout is 300 ms) |

The detector is the cost: three YOLOX-tiny on the CPU, about 35 ms a frame each, are most of what the stack adds, and the pace of the bag is theirs and the clustering's together. The
numbers are of the Mac, not of the target (aarch64 Linux): the detector there has the GPU of upstream's TensorRT to go back to.

## Run it

```
./build.sh autoware             # the ports of systems/autoware/ports, then the system
ISUZU_INPUT=<...>/isuzu-localization.mcap systems/autoware/launch/launch.sh up --attach   # the demo: the 18 s of the route, 179 clouds; the bag loops (ISUZU_LOOP= plays it once)
systems/autoware/launch/launch.sh up --attach          # the slice of fixtures/, the tests' fixture: 5 clouds, then 6 s of GNSS and IMU
systems/autoware/launch/launch.sh down
```

Watch the route bag. The slice's clouds come in its first 0.5 s, before the first GNSS fix, so the EKF has no pose for them and the
viewer cannot place their boxes in the map.

Every node follows the player's `/clock` and takes part in the lockstep, the EKF too (`AUTOWARE_EKF_OPEN_LOOP=1` takes it out): the
player sends the next 20 ms of the bag when they have finished the last, so the slowest (the clustering) sets the pace, and no sample is
lost between them. The chunks are 20 ms (`ISUZU_CHUNK`), the period of the EKF. On the route bag a lap plays at about real time. One to
four times a lap a node misses a wake-up and the replay stops for 200 ms, then catches up at twice real time (Hypha #439, #440). The
replay waits for its slowest node, so other load on the machine (a build) shows as pauses too.

No node but the tracker and the grid map read the dynamic transforms (`tf_topic = ""` of the ports: `/tf_static` only): their lookups are static or of one frame,
and a node that reads `/tf` and publishes it would wait for its own report in the lockstep (Hypha #404), while one that steps on sparse clouds
would not drain it. The tracker and the grid map need the pose of the vehicle in the map, the `/tf` of the EKF, and step on the clouds (10 Hz): they
do not publish `/tf`, and on the route bag the clouds go on as long as the poses do. On the slice, whose clouds end at 0.5 s while the EKF goes on
for 6 s, their `/tf` input loses samples (a warning: the input is advisory, the run goes on).

At each loop of the bag every node on `/clock` builds its node again in its own process (nothing rewinds in place, Hypha #414 and #443),
and the initializer activates the EKF again once it has sent the initial pose. Foxglove or ASUlyzer: `ws://localhost:8768`, layout `launch/foxglove_layout.json`
(import it again after an update: its drawings are user scripts of the layout). Its tabs: **Drive**, the chase view (the lidar by height, the car and
its EKF trail, the tracks, the grid map, the camera frustums), the three cameras with YOLOX's boxes, the speed, the GNSS on a map and one light for the
stack; **Perception**, each stage of the chain as a 3D layer, the rectified cameras with their boxes and the points and objects each stage passes on;
**Localization**, the GNSS on the map, the EKF and GNSS tracks from above, and the EKF against the GNSS, the gyro odometer and the IMU; **System**, a light
for each node (from its `~/state`: a node not heard for 3 s is down), their states and step times, health over time, stage times and the diagnostics;
**Soak**, for the soak run (`soak/README.md`).

## A city: the CMHT drive

The Isuzu bags look at a park. A drive of the CMHT autonomous dataset (McMaster University, CC0, https://doi.org/10.20383/103.01024; one MCAP a
drive in `Voxel51/cmht-autonomous-driving` on Hugging Face) has the streets of Hamilton (Ontario) at dusk: a retail parking lot, suburban
roads with traffic lights and traffic (30 to 150 s), a parkway up the escarpment with cars and trucks (180 to 390 s) and the city again,
8 km in 9 minutes, with a Velodyne HDL-32E (10 Hz), a front camera (1280 x 720, 10 Hz) and the GNSS of the lidar.

```
pip install mcap mcap-ros2-support numpy pillow kiss-icp
mkdir -p data/cmht && cd data/cmht                                             # data/ of the repository: ignored by git (too large)
curl -L -o dusk_clear_0.mcap https://huggingface.co/datasets/Voxel51/cmht-autonomous-driving/resolve/main/data/dusk_clear_0.mcap   # 25 GB
../../systems/autoware/fixtures/make_cmht_bag.py dusk_clear_0.mcap cmht_dusk_clear_0.db3   # [start_s [duration_s]] for a part of it; about 6 min for all
hypha convert --xyzirc /sensing/lidar/concatenated/pointcloud -o cmht_dusk_clear_0.mcap cmht_dusk_clear_0.db3 && rm cmht_dusk_clear_0.db3   # 3.7 GB
cd ../..
CMHT_INPUT=data/cmht/cmht_dusk_clear_0.mcap systems/autoware/launch/launch.sh up --attach   # CMHT_START=2024-03-24T22:45:41Z skips the parking lot
```

`launch/cmht.toml` is the stack of `launch/autoware.toml` on it, with the configs of `config/cmht/` where the drive differs:

- **One camera.** Its chain (decompressor, rectify, resize, YOLOX) is the stack's top camera, so the layout's top panels show it; the left and
  right panels stay empty. The fusion has the one camera, keeps the clusters that no ROI labels (as UNKNOWN: the camera sees only ahead) and
  gives a vehicle's label at an IoU of 0.35 (the 32 rings of the lidar cover less of a car than a camera box does: `config/cmht/roi_cluster_fusion.toml`).
- **No GNSS/INS chain.** The GNSS of the dataset gives a new position about every 4 s and its IMU is not calibrated. Upstream's EKF fuses a
  scan matcher's pose (NDT on a map); the converter runs a lidar odometry (KISS-ICP) on the clouds and records its pose and its twist where
  the EKF takes them, and the initializer starts the EKF on its first pose. The fix is in the bag for the map panel.

What the converter does to the dataset's MCAP (its header says why): the stamps (every header is `sec: 1`) from the log times, a scan at its
start; the cloud in `base_link` on the ground below the lidar (1.68 m, its tilt fitted to the ground); the camera as JPEG with a camera info
fitted to the dataset's 2D labels, which are projections of its 3D labels (a pinhole: 0.01 px); a tf_static once a second; the odometry,
planar, turned onto the GNSS track. The radar, the thermal camera and the labels are left out. On the M1 Pro the stack plays it at about
0.5x real time.

## Test it

```
./test.sh autoware              # builds, then ctest -L autoware
```

`fixtures/isuzu_slice.mcap` (4.7 MB) is 0.5 s of the concatenated cloud (5 clouds) and 6 s of the GSOF records (INS solution and RMS), the IMU
and `/tf_static` of `isuzu-localization.mcap` (all-sensors bag 4 of the Isuzu data, 2022-06-24), cut with `mcap filter` and `mcap merge`.

| Test | What it checks |
|---|---|
| `autoware_perception_replay_test` | The clouds through crop box, ground filter, clustering, shape estimation, feature remover and tracker, each node on its own harness: the box is empty, the ground is gone, a cluster is a cluster (>= 10 points, centroid inside it); the numbers of the recording within a margin for another libm; the crop and the ground repeat to the bit, the clusters repeat in count and size (the voxel-grid clustering shuffles with a static engine: upstream) |
| (the same test, the last stages) | The shape estimation's objects through the feature remover (the objects as they are, without their clusters) and the tracker (the vehicle stands in the map): tracks in `map`, one id each, more of them scan by scan, and 8 of 10 ids of a scan are the ids of the next |
| (the same test, the grid map) | The raw clouds of the bag and the obstacle clouds of the ground filter through the occupancy grid map (the vehicle stands in the map): a grid of 300 x 300 cells of 0.5 m in `map`, at the stamp of the clouds; the first grid holds the free space of the rays, the obstacles and the unknown (three values), every lethal cell has an obstacle point in it and 97 % of the cells with points are lethal; what the first frame saw is seen again by the second; the grids repeat to the bit |
| `autoware_localization_replay_test` | The loader (the projection of the yaml, once); the GSOF records through the driver (a fix, an orientation and the INS speed for each, on the clock, in `gnss_ins_link`); the poser (poses in the map, headed where the vehicle goes: the frames of the INS orientation); the initializer, the gyro odometer and the EKF (activated by its service): the EKF ends 4 cm from the GNSS, at the INS speed, its diagnostics OK |

## The soak run

[`soak/`](soak/README.md) runs the localization and the perception, cameras included, without a bag, on a simulated drive that has no end, and judges the
run: for a week on a target.

## Diagnostics over HTTP (SOVD)

The launch of the Isuzu bag runs `hypha_sovd`, the diagnostics server of Hypha: the nodes of the stack as apps, their data and the memory of their
faults, at `http://127.0.0.1:8769/api/v1` (`SOVD_PORT`). The faults are kept in `build/sovd-state` (`SOVD_STATE_DIR`) over a restart of the stack;
`curl -X DELETE http://127.0.0.1:8769/api/v1/faults` clears them. On the slice the perception nodes store `STATE` faults: it holds clouds and images in
its first 0.5 s only.

A node that is dead, or silent for 3 s of `/clock`, is `NODE_DEAD`. A stopped `/clock` makes no node silent: it only stops a replay. So a node that hangs
in the lockstep, and stops `/clock` with it, is no fault: the player names it and ends the replay after 5 s.

`systems/autoware/test/sovd_check.sh` checks this on the running stack in about a minute: it stops and kills the EKF and the server, and follows the
faults. It is not one of the tests of `./test.sh` or of CI, since it needs tmux and the whole stack.

## The grid map in Foxglove

`/perception/occupancy_grid_map/map` is a `nav_msgs/OccupancyGrid` in `map`, centred on the vehicle at the cells of its resolution, and the 3D panel of
the layout draws it under the points (free: cyan, occupied: magenta, at 22 % opacity). The node sends what upstream does: the cost of a cell as a
probability from 1 to 99, so a cell that nothing has seen is 50, in the middle of the scale, and the filter that merges the frames lets a cell that is not
seen fade towards it (upstream's `v_ratio`, 0.1). The grid map of upstream's pointcloud based node runs on a GPU: this one runs the same kernels on the CPU
(`ports/autoware_probabilistic_occupancy_grid_map/UPSTREAM.md`).

## Boxes in Foxglove

The clustering has no classes, so every object is UNKNOWN, and the shape estimation fits the convex hull of its points to an UNKNOWN (its box is for a
vehicle label, which a classifier would give). The layout's user script `tracks_boxes` draws each track of the tracker as its footprint, extruded to its
height, with its id (the first bytes of its uuid) and its speed above it and an arrow along its velocity, as long as the distance it goes in a second, in
the 3D panel (`/studio_script/tracks/boxes`). The tracker's polygon tracker sends no motion for an UNKNOWN in upstream's parameter file (a velocity of an
unclassified object is a guess): `config/multi_object_tracker.toml` turns it on, to show the velocities. The script `shape_estimation_boxes` draws the
shape estimation's objects, as before (`/studio_script/shape_estimation/boxes`, hidden in the layout: the tracks show the same objects). Import
`launch/foxglove_layout.json` again after an update: the scripts are part of the layout.

## What is not here

- The bag has no vehicle velocity report and no map: the INS speed and a projection file stand in (see above); the pose initializer is the
  system's initializer.
- `concatenate_and_time_sync` (the bag's cloud is already concatenated) and the pose initializer are not ported.
- The CMHT drive has no map either, and no scan matcher is ported: its pose is the converter's lidar odometry (see above).
