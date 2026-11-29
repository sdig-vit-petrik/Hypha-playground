# systems/autoware

The Autoware stack of the ports on the Isuzu bags, with no shim: the perception chain and the localization chain, the launch of them, and
the McapReplay regression tests of both over a slice of the bag.

```
bag ── /sensing/lidar/concatenated/pointcloud ─▶ crop box ─▶ ground filter ─▶ voxel grid based euclidean cluster ─▶ shape estimation ─▶ objects (shape, pose)
bag ── /gnss/fix ─▶ isuzu_adapter ─▶ gnss_poser ─▶ isuzu_initializer ─┬─ initialpose ──────────────────────────────┐
        (clock, frame, map projection)   (pose in the map)            └─ vehicle twist ─▶ gyro_odometer ◀─ IMU ────┴─▶ ekf_localizer ─▶ kinematic_state, /tf
```

The nodes are the ports (`autoware_crop_box_filter`, `autoware_ground_filter`, `autoware_euclidean_cluster`, `autoware_shape_estimation`, `autoware_gnss_poser`,
`autoware_gyro_odometer`, `autoware_ekf_localizer`). `app/` has two nodes that are the system's own, because the bag is what it is:

| Node | Why |
|---|---|
| `autoware_isuzu_adapter` | The bag's GNSS fix is stamped in GPS time and in the INS's own frame `POS_REF`, which is not on the transform tree; there is no map, so no map projection loader. The adapter sends the fix again on the clock in `gnss_ins_link`, and the projection of the map (a local Cartesian frame about the first fix), latched. |
| `autoware_isuzu_initializer` | Upstream starts the EKF with the pose initializer and reads the vehicle's velocity report; the bag has neither. The first pose of the poser is the initial pose, and the speed over the poses (0.2 s) is the twist of the vehicle (forward). The EKF is activated by its service, which the launch calls after each start of the EKF. |

## Run it

```
for p in autoware_crop_box_filter autoware_ground_filter autoware_euclidean_cluster autoware_gyro_odometer autoware_gnss_poser autoware_ekf_localizer; do scripts/build.sh $p; done
cmake -S systems/autoware -B build/autoware -DCMAKE_PREFIX_PATH=.sdk && cmake --build build/autoware
systems/autoware/launch/launch.sh up --attach          # the slice of fixtures/: 5 clouds, 6 s of GNSS and IMU; the bag loops (ISUZU_LOOP= plays it once)
ISUZU_INPUT=<...>/all-sensors-bag4-slice-a.mcap systems/autoware/launch/launch.sh up   # the 18 s of the route, 179 clouds
systems/autoware/launch/launch.sh down
```

Every node follows the player's `/clock` and takes part in its lockstep: the player sends the next 100 ms of the bag when every node has
finished the last. The slowest node sets the pace (the EKF, here: about 0.8x of real time on the full slice); no sample is lost. The lockstep
needs the data to flow one way, which is why the adapter and the initializer are two nodes. At each loop of the bag every node exits 75 (nothing rewinds in place) and its unit starts it again; the EKF's unit activates it after each start. Foxglove: `ws://localhost:8768`, layout `launch/foxglove_layout.json`.

## Test it

```
scripts/build.sh autoware        # ctest -L autoware
```

`fixtures/isuzu_slice.mcap` (4.7 MB) is 0.5 s of the concatenated cloud (5 clouds) and 6 s of the GNSS fix, IMU and `/tf`, `/tf_static` of
`all-sensors-bag4-slice-a.mcap` (all-sensors bag 4 of the Isuzu data, 2022-06-24), cut with `mcap filter` and `mcap merge`.

| Test | What it checks |
|---|---|
| `autoware_perception_replay_test` | The clouds through crop box, ground filter, clustering and shape estimation, each node on its own harness: the box is empty, the ground is gone, a cluster is a cluster (>= 10 points, centroid inside it); the numbers of the recording within a margin for another libm; the crop and the ground repeat to the bit, the clusters repeat in count and size (the voxel-grid clustering shuffles with a static engine: upstream) |
| `autoware_localization_replay_test` | The fixes through the adapter (clock, frame, projection), the poser (every pose is the lever arm of the INS from the projected antenna), the initializer (the first pose is the initial pose; the speed), the gyro odometer and the EKF (activated by its service): the EKF ends 3 cm from the GNSS, at the speed of the vehicle, its diagnostics OK |

## Boxes in Foxglove

The clustering has no classes, so every object is UNKNOWN, and the shape estimation fits the convex hull of its points to an UNKNOWN (its box is for a
vehicle label, which a classifier would give). The layout's user script `shape_estimation_boxes` draws each object as its footprint, extruded to its
height, and as the smallest oriented box around it (a display aid), in the 3D panel (`/studio_script/shape_estimation/boxes`). Import
`launch/foxglove_layout.json` again after an update: the script is part of the layout.

## What is not here

- The bag has no vehicle velocity report, no map and no GNSS/INS orientation message of the stack: the initializer and the poser's
  orientation from the motion stand in (see above). An Applanix driver port would give the INS speed and orientation.
- `concatenate_and_time_sync` (the bag's cloud is already concatenated), the tracking of the old example (shape estimation,
  feature remover, multi-object tracker) and the pose initializer are not ported.
