#!/usr/bin/env python3
"""The parameters of the ROS 2 side of the Autoware comparison, from the TOML files of the Hypha side.

    params.py <config dir> <out dir>            one <node>.param.yaml per node, in ROS 2 form (/**: ros__parameters: ...)
    params.py --table <config dir> [--upstream <install prefix> | --image <tag>]
                                                Markdown: the parameters, where each value comes from, what stays at the upstream
                                                default, and what ROS 2 does beyond the port

The TOML files of systems/autoware/config are the one source of the values: the ROS 2 side takes each value from there, under the
name upstream gives it (UPSTREAM.md of each port: the ports keep upstream's names, `tolerance_m`, `wheel_base_m` and the groups of
the yaml files being the few exceptions). The mapping table below has one entry for every TOML key of every node. A key without an
entry raises KeyError that names it: nothing is dropped silently. A key that is of Hypha's own (the bound of a shared-memory slot,
the staleness limit of an input, the topic of the dynamic transforms) has an entry that says so (`Hypha`), and the table lists it.

A parameter that the port does not have keeps its upstream default: the launch file loads upstream's own parameter files first and
the files of this script after them. `--table` lists those, from the parameter files of the image (and `verify_params.py` lists
what the running nodes declare beyond all of those).

The adapters (lvx_client, isuzu_initializer) are not Autoware's nodes: their topics are parameters, taken from the `[ports]` of the TOML.

Python 3.11 or later (tomllib); the launch file only imports NODES, which needs no TOML. Written files and tables need nothing else; `--table` with an upstream directory needs PyYAML.
"""
from __future__ import annotations

import argparse
import json
import re
import sys
import tarfile
import tempfile
from dataclasses import dataclass, field
from pathlib import Path

try:
    import tomllib
except ImportError:  # pragma: no cover: Python 3.10 (the image) has no tomllib; the launch file imports this module for NODES only
    try:
        import tomli as tomllib  # type: ignore[no-redef]
    except ImportError:
        tomllib = None  # type: ignore[assignment]


# --------------------------------------------------------------------------------------------------------------------------
# The TOML side: the include of the Hypha rules, the keys

def _bare(part: str) -> bool:
    return re.fullmatch(r"[A-Za-z0-9_-]+", part) is not None


def key_text(path: tuple[str, ...]) -> str:
    """The dotted text of a key path; a part that has a dot (`gsof.ins_solution_49`) is quoted, as in the TOML."""
    return ".".join(part if _bare(part) else f'"{part}"' for part in path)


def leaves(table: dict, prefix: tuple[str, ...] = ()):
    """(path, value) of every value that is not a table. An array (also of tables) is one value."""
    for key, value in table.items():
        if isinstance(value, dict):
            yield from leaves(value, prefix + (key,))
        else:
            yield prefix + (key,), value


def _merge(base: dict, over: dict, where: tuple[str, ...], strict: bool, source: Path) -> dict:
    """Deep merge of `over` into a copy of `base`: tables merge, any other value is replaced. `strict` refuses a key of both."""
    out = dict(base)
    for key, value in over.items():
        here = where + (key,)
        if key in out and isinstance(out[key], dict) and isinstance(value, dict):
            out[key] = _merge(out[key], value, here, strict, source)
        elif key in out and strict:
            raise ValueError(f"{source}: the key {key_text(here)} is in two files that are merged (a conflict)")
        else:
            out[key] = value
    return out


def load_toml(path: Path, _root: bool = True) -> dict:
    """The TOML file with its `include` resolved as Hypha does: the files of `include` (relative to this file) are merged; a key
    of two included files is a conflict; the file of the config itself wins over what it includes."""
    if tomllib is None:
        raise RuntimeError("params.py reads TOML: Python 3.11 or later (tomllib), or tomli")
    path = Path(path)
    data = tomllib.loads(path.read_text(encoding="utf-8"))
    included: dict = {}
    for name in data.pop("include", []):
        included = _merge(included, load_toml(path.parent / name, _root=False), (), True, path)
    return _merge(included, data, (), not _root, path)


# --------------------------------------------------------------------------------------------------------------------------
# The mapping table

@dataclass(frozen=True)
class Hypha:
    """A TOML key of Hypha's own: it has no parameter on the ROS 2 side. The reason is listed by `--table`."""
    reason: str


def _strip_suffix(suffix: str):
    def fn(path, value):
        if not isinstance(value, str) or not value.endswith(suffix):
            raise ValueError(f"{key_text(path)} = {value!r} does not end with {suffix}")
        return value[: -len(suffix)]
    return fn


@dataclass(frozen=True)
class To:
    """The key goes to the parameter `name`; `convert` makes the value of the parameter from the one of the TOML."""
    name: str
    convert: object = None


def special(fn):
    """The key makes several parameters: fn(path, value) -> {name: value}."""
    return fn


# What Hypha has that rclcpp does not (the reasons are what `--table` prints)
NODE_NAME = Hypha("the name of the node: the launch file gives the node this name")
LOG = Hypha("Hypha's logger (rclcpp's console logger, at its default level)")
PORTS = Hypha("the topics: remaps in ros2/launch/stack.launch.py (a test checks that each topic of the TOML is there)")
TF_TOPIC = Hypha("the topic of the dynamic transforms that Hypha reads (\"\" is /tf_static only); a tf2 listener of rclcpp always listens to /tf too")
CLOUD_BYTES = Hypha("the bound of the shared-memory slot of Hypha's output (a topic of DDS has none)")
QUEUE_HYPHA = Hypha("the depth of the policy of Hypha's service for the input (rclcpp's subscription has the depth of its QoS, upstream's default)")


def identity(*names: str) -> dict:
    return {name: To(name) for name in names}


def _tracker_channels(path, value):
    """[[input_channels]]: the entries are the channels of the detection ports in order (detection01, ...). Upstream names the
    channel on `input/detectionNN/channel` and gives its values under `input_channels.<channel>` (flags and optional groups)."""
    out = {f"input/detection{n:02d}/channel": "none" for n in range(1, 13)}
    for index, entry in enumerate(value):
        channel = entry["channel"]
        out[f"input/detection{index + 1:02d}/channel"] = channel
        base = f"input_channels.{channel}"
        for key, item in entry.items():
            if key == "channel":
                continue
            if key == "associator_type":
                out[f"{base}.associator_type"] = item
            elif key.startswith("can_"):
                out[f"{base}.flags.{key}"] = item
            elif key in ("name", "short_name"):
                out[f"{base}.optional.{key}"] = item
            else:
                raise KeyError(f"multi_object_tracker.toml: input_channels[{index}].{key} has no mapping")
    return out


def _port(name: str, convert=None):
    return To(name, convert)


@dataclass
class NodeSpec:
    toml: str                       # the file of systems/autoware/config
    package: str
    executable: str
    mapping: dict                   # TOML key (dotted text, or `prefix.*`) -> To | Hypha | callable
    upstream: list = field(default_factory=list)   # (package, file of its config/) loaded before ours, in order
    fixed: dict = field(default_factory=dict)      # parameter -> (value, why): upstream wants it and no TOML key has it
    beyond: list = field(default_factory=list)     # what ROS 2 does that the port does not
    plugin: str = ""                # the component, where the node can be composed


_FRAMEWORK = "every rclcpp node: /rosout, /parameter_events, the parameter services, the /clock subscription of use_sim_time"

NODES: dict[str, NodeSpec] = {
    "crop_box_filter": NodeSpec(
        toml="crop_box_filter.toml",
        package="autoware_crop_box_filter",
        executable="crop_box_filter",
        plugin="autoware::crop_box_filter::CropBoxFilterNode",
        upstream=[("autoware_crop_box_filter", "crop_box_filter_node.param.yaml")],
        mapping={
            **identity("min_x", "max_x", "min_y", "max_y", "min_z", "max_z", "negative",
                       "input_pointcloud_frame", "input_frame", "output_frame"),
            # upstream's own parameter, its default is 5; the port bounds it by the depth of its policy (3) and the system's file has 3
            "max_queue_size": To("max_queue_size"),
            "tf_topic": TF_TOPIC,
            "cloud_max_bytes": CLOUD_BYTES,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "debug/cyclic_time_ms, debug/processing_time_ms, debug/pipeline_latency_ms (autoware_utils_debug::DebugPublisher; the port does not take them)",
            "published_time (sent only while somebody subscribes)",
            "a tf2 TransformListener: subscriptions of /tf and /tf_static (the port reads /tf_static only: tf_topic = \"\")",
            "the dynamic parameter callback",
            _FRAMEWORK,
        ],
    ),
    "ground_filter": NodeSpec(
        toml="ground_filter.toml",
        package="autoware_ground_filter",
        executable="ground_filter_node",
        plugin="autoware::ground_filter::GroundFilterComponent",
        upstream=[("autoware_ground_filter", "ground_filter.param.yaml"),
                  ("autoware_vehicle_info_utils", "vehicle_info.param.yaml")],
        mapping={
            **identity("global_slope_max_angle_deg", "local_slope_max_angle_deg", "split_points_distance_tolerance",
                       "use_virtual_ground_point", "split_height_distance", "non_ground_height_threshold", "grid_size_m",
                       "grid_mode_switch_radius", "ground_grid_buffer_size", "detection_range_z_max", "elevation_grid_mode",
                       "low_priority_region_x", "center_pcl_shift", "radial_divider_angle_deg", "use_recheck_ground_cluster",
                       "use_lowest_point"),
            # the port takes the two numbers of the vehicle that the filter reads from autoware_vehicle_info_utils' vehicle_info.param.yaml
            "wheel_base_m": To("wheel_base"),
            "vehicle_height_m": To("vehicle_height"),
            "max_queue_size": To("max_queue_size"),
            "cloud_max_bytes": CLOUD_BYTES,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "debug/cyclic_time_ms, debug/processing_time_ms (the port does not take them)",
            "published_time (sent only while somebody subscribes)",
            "use_indices, latched_indices, approximate_sync (the port does not offer them: upstream's defaults, false)",
            "publish_processing_time_detail (false, the port keeps nothing of it)",
            _FRAMEWORK,
        ],
    ),
    "voxel_grid_based_euclidean_cluster": NodeSpec(
        toml="voxel_grid_based_euclidean_cluster.toml",
        package="autoware_euclidean_cluster",
        executable="voxel_grid_based_euclidean_cluster_node",
        plugin="autoware::euclidean_cluster::VoxelGridBasedEuclideanClusterNode",
        upstream=[("autoware_euclidean_cluster", "voxel_grid_based_euclidean_cluster.param.yaml")],
        mapping={
            **identity("tolerance_m", "voxel_leaf_size_m", "min_points_per_voxel", "min_points_per_cluster",
                       "max_voxels_per_cluster", "large_cluster_voxel_count_threshold", "large_cluster_max_points_per_voxel",
                       "use_height"),
            "max_queue_size": QUEUE_HYPHA,
            "output_max_bytes": CLOUD_BYTES,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "the debug topics are the port's too (debug/clusters, cyclic, processing time, pipeline latency): none beyond",
            _FRAMEWORK,
        ],
    ),
    "shape_estimation": NodeSpec(
        toml="shape_estimation.toml",
        package="autoware_shape_estimation",
        executable="shape_estimation_node",
        plugin="autoware::shape_estimation::ShapeEstimationNode",
        upstream=[("autoware_shape_estimation", "shape_estimation.param.yaml")],
        mapping={
            **identity("use_corrector", "use_filter", "use_vehicle_reference_yaw", "use_vehicle_reference_shape_size",
                       "use_boost_bbox_optimizer", "fix_filtered_objects_label_to_unknown"),
            "max_queue_size": QUEUE_HYPHA,
            "output_max_bytes": CLOUD_BYTES,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "published_time (sent only while somebody subscribes)",
            "model_params.* (the TensorRT model: use_ml_shape_estimator false, upstream's default; not built in either image)",
            _FRAMEWORK,
        ],
    ),
    "detected_object_feature_remover": NodeSpec(
        toml="detected_object_feature_remover.toml",
        package="autoware_detected_object_feature_remover",
        executable="detected_object_feature_remover_node",
        plugin="autoware::detected_object_feature_remover::DetectedObjectFeatureRemover",
        mapping={
            **identity("run_convex_hull_conversion"),
            "max_queue_size": QUEUE_HYPHA,
            "output_max_bytes": CLOUD_BYTES,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "published_time (sent only while somebody subscribes)",
            _FRAMEWORK,
        ],
    ),
    "multi_object_tracker": NodeSpec(
        toml="multi_object_tracker.toml",
        package="autoware_multi_object_tracker",
        executable="multi_object_tracker_node",
        plugin="autoware::multi_object_tracker::MultiObjectTracker",
        upstream=[("autoware_multi_object_tracker", "multi_object_tracker_node.param.yaml"),
                  ("autoware_multi_object_tracker", "data_association_matrix.param.yaml"),
                  ("autoware_multi_object_tracker", "input_channels.param.yaml")],
        mapping={
            **identity("world_frame_id", "ego_frame_id", "publish_on_timer", "publish_rate", "ego_source", "delay_compensation",
                       "consider_odometry_uncertainty", "publish_merged_objects",
                       "pruning_pedestrian_pair_min_iou", "pruning_known_pair_min_iou", "pruning_unknown_pair_min_giou",
                       "pruning_unknown_pair_max_gap", "unknown_association_giou_threshold", "publish_tentative_objects",
                       "diagnostics_warn_delay", "diagnostics_error_delay", "diagnostics_warn_extrapolation",
                       "diagnostics_error_extrapolation"),
            # the three groups of upstream's yaml files, as the TOML has them (the same names and nesting)
            "tracker_configs.*": To("="),
            "tracker_assignment.*": To("="),
            "tracker_profiles.*": To("="),
            "input_channels": special(_tracker_channels),
            "tf_topic": TF_TOPIC,
            "output_max_bytes": CLOUD_BYTES,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "the debugger: diagnostics on /diagnostics (the port has the same), published_time (only while subscribed)",
            "publish_processing_time, publish_processing_time_detail, publish_debug_markers (false: upstream's, the port does not take them)",
            "a tf2 TransformListener on /tf and /tf_static (ego_source tf: the map to base_link transform of the EKF)",
            "the unused channels of input_channels.param.yaml (loaded, not used)",
            _FRAMEWORK,
        ],
    ),
    "map_projection_loader": NodeSpec(
        toml="map_projection_loader.toml",
        package="autoware_map_projection_loader",
        executable="autoware_map_projection_loader_node",
        plugin="autoware::map_projection_loader::MapProjectionLoader",
        mapping={
            # the path is relative to the directory the node runs in (systems/autoware): the launch file runs the node there
            "map_projector_info_path": To("map_projector_info_path"),
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        fixed={"lanelet2_map_path": ("", "upstream declares it without a default (the deprecated fallback: the projection read from the map); the port has no such parameter")},
        beyond=[_FRAMEWORK],
    ),
    "gnss_poser": NodeSpec(
        toml="gnss_poser.toml",
        package="autoware_gnss_poser",
        executable="gnss_poser",
        plugin="autoware::gnss_poser::GNSSPoser",
        upstream=[("autoware_gnss_poser", "gnss_poser.param.yaml")],
        mapping={
            **identity("base_frame", "gnss_base_frame", "map_frame", "buff_epoch", "use_gnss_ins_orientation",
                       "gnss_pose_pub_method"),
            "tf_topic": TF_TOPIC,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "a tf2 TransformListener and TransformBroadcaster (/tf, /tf_static); the port reads /tf_static only",
            _FRAMEWORK,
        ],
    ),
    "gyro_odometer": NodeSpec(
        toml="gyro_odometer.toml",
        package="autoware_gyro_odometer",
        executable="autoware_gyro_odometer_node",
        plugin="autoware::gyro_odometer::GyroOdometerNode",
        upstream=[("autoware_gyro_odometer", "gyro_odometer.param.yaml")],
        mapping={
            **identity("output_frame", "message_timeout_sec"),
            "tf_topic": TF_TOPIC,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "a tf2 TransformListener on /tf and /tf_static (the port reads /tf_static only)",
            "the diagnostics interface (the port has /diagnostics too)",
            _FRAMEWORK,
        ],
    ),
    "ekf_localizer": NodeSpec(
        toml="ekf_localizer.toml",
        package="autoware_ekf_localizer",
        executable="autoware_ekf_localizer_node",
        plugin="autoware::ekf_localizer::EKFLocalizerNode",
        upstream=[("autoware_ekf_localizer", "ekf_localizer.param.yaml")],
        mapping={
            **identity("node.show_debug_info", "node.enable_yaw_bias_estimation", "node.predict_frequency", "node.tf_rate",
                       "node.extend_state_step",
                       "pose_measurement.pose_additional_delay", "pose_measurement.pose_smoothing_steps",
                       "pose_measurement.max_pose_queue_size", "pose_measurement.pose_gate_dist",
                       "twist_measurement.twist_additional_delay", "twist_measurement.twist_smoothing_steps",
                       "twist_measurement.max_twist_queue_size", "twist_measurement.twist_gate_dist",
                       "process_noise.proc_stddev_yaw_c", "process_noise.proc_stddev_vx_c", "process_noise.proc_stddev_wz_c",
                       "simple_1d_filter_parameters.z_filter_proc_dev", "simple_1d_filter_parameters.roll_filter_proc_dev",
                       "simple_1d_filter_parameters.pitch_filter_proc_dev",
                       "diagnostics.pose_no_update_count_threshold_warn", "diagnostics.pose_no_update_count_threshold_error",
                       "diagnostics.twist_no_update_count_threshold_warn", "diagnostics.twist_no_update_count_threshold_error",
                       "diagnostics.ellipse_scale", "diagnostics.error_ellipse_size", "diagnostics.warn_ellipse_size",
                       "diagnostics.error_ellipse_size_lateral_direction", "diagnostics.warn_ellipse_size_lateral_direction",
                       "diagnostics.diagnostics_publish_frequency",
                       "misc.threshold_observable_velocity_mps", "misc.pose_frame_id"),
            "tf_topic": TF_TOPIC,
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG, "ports.*": PORTS,
        },
        beyond=[
            "a tf2 TransformListener on /tf and /tf_static (the port reads /tf_static only)",
            _FRAMEWORK,
        ],
    ),
    "lvx_client": NodeSpec(
        toml="lvx_client.toml",
        package="compare_adapters",
        executable="lvx_replay_node",
        plugin="compare_adapters::LvxReplayNode",
        mapping={
            **identity("parent_frame", "child_frame", "base_frame", "gnss_ins_frame_id", "time_source", "publish_gsof_msgs",
                       "publish_ros_msgs", "publish_autoware_msgs", "publish_twist_msgs", "enable_ned2enu_transform",
                       "global_pose", "publish_tf"),
            # the topics of the ports are parameters of the adapter ("" turns an output off, as in the TOML)
            'ports.inputs."gsof.ins_solution_49".topic': To("input_gsof_49_topic"),
            'ports.inputs."gsof.ins_solution_49".silence_ms': Hypha("the staleness limit of an input"),
            'ports.inputs."gsof.ins_solution_rms_50".topic': To("input_gsof_50_topic"),
            'ports.outputs."gnss.fix".topic': To("navsat_topic"),
            "ports.outputs.odom.topic": To("odom_topic"),
            "ports.outputs.imu_raw.topic": To("imu_topic"),
            "ports.outputs.autoware_orientation.topic": To("orientation_topic"),
            "ports.outputs.twist_with_covariance.topic": To("twist_topic"),
            'ports.outputs."gsof.ins_solution_49".topic': To("gsof_49_topic"),
            'ports.outputs."gsof.ins_solution_rms_50".topic': To("gsof_50_topic"),
            "ports.outputs.tf.topic": To("tf_topic"),
            "ports.inputs.set_origin_request.*": Hypha("a request and reply topic pair of Hypha is a service in ROS 2: /lvx_client/set_origin, created by the adapter"),
            "ports.outputs.set_origin_reply.*": Hypha("the reply of that service"),
            "ports.inputs.reset_origin_request.*": Hypha("a request and reply topic pair of Hypha is a service in ROS 2: /lvx_client/reset_origin, created by the adapter"),
            "ports.outputs.reset_origin_reply.*": Hypha("the reply of that service"),
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG,
        },
        beyond=[_FRAMEWORK],
    ),
    "isuzu_initializer": NodeSpec(
        toml="isuzu_initializer.toml",
        package="compare_adapters",
        executable="isuzu_initializer_node",
        plugin="compare_adapters::IsuzuInitializerNode",
        mapping={
            "ports.inputs.gnss_pose_cov.topic": To("gnss_pose_cov_topic"),
            "ports.inputs.gnss_pose_cov.silence_ms": Hypha("the staleness limit of an input"),
            "ports.outputs.initialpose.topic": To("initialpose_topic"),
            # the request and reply topics of Hypha are one service of ROS 2, named by the request topic without its suffix
            "ports.outputs.activate_ekf_request.topic": To("activate_ekf_service", _strip_suffix("/request")),
            "ports.inputs.activate_ekf_reply.topic": Hypha("the reply of the service named by the request topic"),
            "node.name": NODE_NAME, "log.level": LOG, "log.console": LOG,
        },
        beyond=["wait_for_subscriber (true) and the service_is_ready guard: DDS loses a sample sent before the subscription is discovered (adapter parameter, default)",
                _FRAMEWORK],
    ),
}

# What the launch needs of a node that is not a parameter: name = the TOML's node name
MAPPINGS = {name: spec.mapping for name, spec in NODES.items()}


# --------------------------------------------------------------------------------------------------------------------------
# Translation

def _lookup(mapping: dict, text: str):
    if text in mapping:
        return mapping[text], text
    best = None
    for entry in mapping:
        if entry.endswith(".*") and text.startswith(entry[:-1]) and (best is None or len(entry) > len(best)):
            best = entry
    if best is None:
        return None, None
    return mapping[best], best


def translate(toml_path: Path, mapping: dict) -> dict:
    """{parameter name (dotted, as ROS flattens a yaml group): value} of a TOML file (with its includes) under `mapping`.

    Raises KeyError naming the TOML key that has no entry. A Hypha entry drops the key, and says so in the mapping."""
    toml_path = Path(toml_path)
    out: dict = {}
    source: dict = {}
    for path, value in leaves(load_toml(toml_path)):
        text = key_text(path)
        entry, matched = _lookup(mapping, text)
        if entry is None:
            raise KeyError(f"{toml_path.name}: the TOML key {text} has no entry in the mapping (no parameter is dropped silently)")
        if isinstance(entry, Hypha):
            continue
        if isinstance(entry, To):
            name = text if entry.name == "=" else entry.name
            if entry.convert is not None:
                value = entry.convert(path, value)
            made = {name: value}
        elif callable(entry):
            made = entry(path, value)
        else:
            raise TypeError(f"the entry of {matched} is {entry!r}")
        for name, item in made.items():
            if name in out:
                raise ValueError(f"{toml_path.name}: {text} and {source[name]} both give the parameter {name}")
            out[name] = item
            source[name] = text
    return out


def translate_node(name: str, config_dir: Path) -> dict:
    """The parameters of one node: its TOML file in `config_dir`, plus what upstream requires that no TOML key gives."""
    spec = NODES[name]
    out = translate(Path(config_dir) / spec.toml, spec.mapping)
    for key, (value, _why) in spec.fixed.items():
        if key in out:
            raise ValueError(f"{spec.toml}: {key} is fixed by the mapping and also given by the TOML")
        out[key] = value
    return out


# --------------------------------------------------------------------------------------------------------------------------
# The ROS 2 yaml

_YAML_WORDS = {"y", "n", "yes", "no", "true", "false", "on", "off", "null", "~"}


def _yaml_key(key: str) -> str:
    if re.fullmatch(r"[A-Za-z_][A-Za-z0-9_/]*", key) and key.lower() not in _YAML_WORDS:
        return key
    return json.dumps(key)


def _yaml_scalar(value) -> str:
    if value is True:
        return "true"
    if value is False:
        return "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        text = repr(value)
        if "e" in text and "." not in text.split("e")[0]:
            mantissa, exponent = text.split("e")
            text = f"{mantissa}.0e{exponent}"
        elif "." not in text and "e" not in text and "n" not in text:
            text += ".0"
        return text
    if isinstance(value, str):
        return json.dumps(value, ensure_ascii=False)
    if isinstance(value, list):
        return "[" + ", ".join(_yaml_scalar(v) for v in value) + "]"
    raise TypeError(f"no yaml for {value!r}")


def nest(flat: dict) -> dict:
    tree: dict = {}
    for name, value in flat.items():
        parts = name.split(".")
        node = tree
        for part in parts[:-1]:
            node = node.setdefault(part, {})
            if not isinstance(node, dict):
                raise ValueError(f"the parameter {name} has a leaf for a parent")
        if parts[-1] in node:
            raise ValueError(f"the parameter {name} is both a value and a group")
        node[parts[-1]] = value
    return tree


def flatten(tree: dict, prefix: str = "") -> dict:
    out: dict = {}
    for key, value in tree.items():
        name = f"{prefix}.{key}" if prefix else str(key)
        if isinstance(value, dict):
            out.update(flatten(value, name))
        else:
            out[name] = value
    return out


def to_yaml(flat: dict) -> str:
    lines = ['"/**":', "  ros__parameters:"]

    def emit(tree: dict, depth: int):
        for key, value in tree.items():
            pad = "  " * depth
            if isinstance(value, dict):
                lines.append(f"{pad}{_yaml_key(key)}:")
                emit(value, depth + 1)
            else:
                lines.append(f"{pad}{_yaml_key(key)}: {_yaml_scalar(value)}")

    emit(nest(flat), 2)
    return "\n".join(lines) + "\n"


def write_all(config_dir: Path, out_dir: Path) -> list[Path]:
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    written = []
    for name in NODES:
        path = out_dir / f"{name}.param.yaml"
        path.write_text(to_yaml(translate_node(name, config_dir)), encoding="utf-8")
        written.append(path)
    return written


# --------------------------------------------------------------------------------------------------------------------------
# The table

def _upstream_flat(upstream: Path | None, spec: NodeSpec) -> dict:
    if upstream is None:
        return {}
    import yaml  # PyYAML, only for the table

    flat: dict = {}
    for package, file in spec.upstream:
        path = Path(upstream) / package / "share" / package / "config" / file
        loaded = yaml.safe_load(path.read_text(encoding="utf-8"))
        flat.update(flatten(loaded["/**"]["ros__parameters"]))
    return flat


def extract_upstream(image: str, into: Path) -> Path:
    """The parameter files of the packages of the image (docker run <image> tar ...) in `into`; returns the prefix."""
    import io
    import subprocess

    packages = sorted({p for spec in NODES.values() for p, _ in spec.upstream})
    command = ["docker", "run", "--rm", image, "tar", "-C", "/opt/autoware/install", "-c"]
    command += [f"{p}/share/{p}/config" for p in packages]
    data = subprocess.run(command, check=True, capture_output=True).stdout
    with tarfile.open(fileobj=io.BytesIO(data)) as archive:
        archive.extractall(into)  # a tar of the image that this script just ran
    return Path(into)


def _show(value) -> str:
    text = _yaml_scalar(value)
    return text if len(text) <= 60 else text[:57] + "..."


def table(config_dir: Path, upstream: Path | None) -> str:
    lines = ["# Parameters of the ROS 2 side", "",
             "Values come from the TOML files of the Hypha system (`systems/autoware/config`), under the names upstream gives them. A parameter",
             "that the port does not have keeps the default of upstream's parameter files (loaded first; the values of the TOML come after them)."
             + ("" if upstream else " This table was made without the parameter files of upstream: pass `--upstream <install prefix>` or `--image <tag>` to list the defaults."),
             "", "| node | package | from the TOML | Hypha-only keys | upstream defaults kept | required by upstream |", "|---|---|---|---|---|---|"]
    sections = []
    for name, spec in NODES.items():
        merged = load_toml(Path(config_dir) / spec.toml)
        hypha_only = []
        for path, _ in leaves(merged):
            entry, matched = _lookup(spec.mapping, key_text(path))
            if isinstance(entry, Hypha):
                hypha_only.append((key_text(path), entry.reason))
        ours = translate_node(name, config_dir)
        theirs = _upstream_flat(upstream, spec)
        kept = {k: v for k, v in theirs.items() if k not in ours}
        required = {k: why for k, (_v, why) in spec.fixed.items()}
        lines.append(f"| {name} | {spec.package} | {len(ours) - len(required)} | {len(hypha_only)} | "
                     f"{len(kept) if upstream else 'n/a'} | {len(required)} |")

        body = [f"## {name}", "", f"`{spec.package}` `{spec.executable}`" + (f", component `{spec.plugin}`" if spec.plugin else ""), "",
                "| parameter | value on ROS 2 | where it comes from |", "|---|---|---|"]
        groups: dict = {}
        for key, value in ours.items():
            top = key.split(".")[0]
            groups.setdefault(top, []).append((key, value))
        for top, items in groups.items():
            if len(items) > 8:
                body.append(f"| `{top}.*` | {len(items)} values | {spec.toml} (the same names) |")
            else:
                for key, value in items:
                    why = "required by upstream, not in the TOML" if key in required else f"{spec.toml}"
                    body.append(f"| `{key}` | {_show(value)} | {why} |")
        if kept:
            body += ["", "Kept at the upstream default (no key in the TOML):", "", "| parameter | upstream default |", "|---|---|"]
            kept_groups: dict = {}
            for key, value in kept.items():
                kept_groups.setdefault(key.split(".")[0], []).append((key, value))
            for top, items in kept_groups.items():
                if len(items) > 8:
                    body.append(f"| `{top}.*` | {len(items)} values |")
                else:
                    body += [f"| `{key}` | {_show(value)} |" for key, value in items]
        if required:
            body += ["", "Required by upstream:", ""] + [f"- `{k}`: {why}" for k, why in required.items()]
        if hypha_only:
            body += ["", "Keys of the TOML that are Hypha's own (no parameter on ROS 2):", ""]
            seen = set()
            for key, reason in hypha_only:
                top = ".".join(key.split(".")[:2]) if key.startswith("ports.") else key
                if (top, reason) in seen:
                    continue
                seen.add((top, reason))
                body.append(f"- `{top}`: {reason}")
        body += ["", "ROS 2 does beyond the port:", ""] + [f"- {item}" for item in spec.beyond] + [""]
        sections.append("\n".join(body))
    return "\n".join(lines) + "\n\n" + "\n".join(sections)


# --------------------------------------------------------------------------------------------------------------------------

def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0], formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--table", action="store_true", help="print the Markdown table of the parameters instead of writing files")
    parser.add_argument("--upstream", type=Path, help="install prefix with <pkg>/share/<pkg>/config of upstream (for --table)")
    parser.add_argument("--image", help="docker image to take upstream's parameter files from (for --table)")
    parser.add_argument("config_dir", type=Path)
    parser.add_argument("out_dir", type=Path, nargs="?")
    args = parser.parse_args(argv)
    if args.table:
        upstream = args.upstream
        if args.image:
            scratch = tempfile.mkdtemp(prefix="upstream-params-")
            upstream = extract_upstream(args.image, Path(scratch))
        print(table(args.config_dir, upstream))
        return 0
    if args.out_dir is None:
        parser.error("out_dir is required")
    try:
        write_all(args.config_dir, args.out_dir)
    except KeyError as error:
        print(f"params.py: {error.args[0]}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
