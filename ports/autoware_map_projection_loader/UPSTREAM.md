# Upstream: autoware_map_projection_loader

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_core |
| Tag | `1.10.0` |
| Commit | `384bcd47e6d2fd21e5954a915153aa5303b34a53` (384bcd4) |
| Package | `map/autoware_map_projection_loader` |
| Source | `.upstream/autoware_core`, cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package. `LICENSE` is the `LICENSE` of `autoware_core` (Apache License 2.0).

## Files taken from upstream

| File | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `include/autoware/map_projection_loader/map_projection_loader.hpp` | 0 | `7eaa3efe` | |
| `src/map_projection_loader.cpp` | 9 | `e875f016` | 1 |
| `test/test_load_info_from_yaml.cpp` | 0 | `cf8316fd` | |
| `test/data/*.yaml` | 0 | (the four of upstream) | |

The message `MapProjectorInfo` is in `ports/autoware_map_msgs/` (shared with `autoware_gnss_poser`, the string constants unquoted: see its README).

## Edits

1. **The projection of a lanelet2 map is not read.** Upstream falls back to `load_info_from_lanelet2_map` when no yaml is found, a way it calls
   deprecated (a TODO to remove it); it needs the whole of Lanelet2's OSM reader (`lanelet2_io`, pugixml) and the extension's map loading. The
   include and the branch are not here: without the yaml the loader throws as upstream does without either file.

## Not taken

`src/load_info_from_lanelet2_map.{hpp,cpp}` and its test (edit 1), `src/map_projection_loader_node.{hpp,cpp}` (the `rclcpp` node), the
launch-tests of the node (`test_node_load_*.test.py`), the launch file. `lanelet2_map_path` is not a parameter.

## The node (written for the port)

`inc/autoware_map_projection_loader/map_projection_loader_node.h`, `src/map_projection_loader_node.cpp`: the constructor reads
`map_projector_info_path` and loads it as upstream's does (an error of the file is a refusal to start, exit 78); the first step sends the projection
once, latched (upstream: transient local). The cycle steps at 1 Hz: it has no input.

## Tests

| File | Source |
|---|---|
| `test/test_load_info_from_yaml.cpp` | upstream's, as it is (gmock) |
| `test/test_map_projection_loader_step.cpp` | the node on the upstream test data: sent once, latched; each type loads; a missing file refuses to start |
| `test/startup_exit_code.cmake` | a missing key, a missing file, a file that is no projection, a number for the path, an unread key, a malformed file, no file: exit 78; a second argument: exit 2; a valid file: it runs |
