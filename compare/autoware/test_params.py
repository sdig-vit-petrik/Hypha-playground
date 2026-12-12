"""Tests of the TOML -> ROS 2 parameter translation (compare/autoware/params.py).

    python3 -m unittest compare/autoware/test_params.py

The sources of truth are the TOML files of the Hypha system (systems/autoware/config): the tests read the values from
there, not from copies.
"""
import sys
import tempfile
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import params  # noqa: E402

sys.path.insert(0, str(HERE / "ros2" / "launch"))
import topics  # noqa: E402

ROOT = HERE.parent.parent
CONFIG = ROOT / "systems" / "autoware" / "config"
# The Hypha side of the comparison names two topics differently from the system (hypha/nodes.txt): its copies of two files
HYPHA = HERE / "hypha"

# The twelve nodes of the comparison: crop_box_filter, ground_filter, voxel_grid_based_euclidean_cluster, shape_estimation,
# detected_object_feature_remover, multi_object_tracker, map_projection_loader, lvx_client (the adapter), gnss_poser,
# gyro_odometer, ekf_localizer, isuzu_initializer (the adapter).
NODES = [
    "crop_box_filter",
    "ground_filter",
    "voxel_grid_based_euclidean_cluster",
    "shape_estimation",
    "detected_object_feature_remover",
    "multi_object_tracker",
    "map_projection_loader",
    "lvx_client",
    "gnss_poser",
    "gyro_odometer",
    "ekf_localizer",
    "isuzu_initializer",
]


def toml_value(name, dotted):
    """A value of the merged TOML of a node, through the include of its port config (the Hypha rules: the file wins)."""
    merged = params.load_toml(CONFIG / f"{name}.toml")
    for part in dotted.split("."):
        merged = merged[part]
    return merged


class CropBox(unittest.TestCase):
    def test_crop_box_values(self):
        out = params.translate(CONFIG / "crop_box_filter.toml", params.MAPPINGS["crop_box_filter"])
        for key in ("min_x", "max_x", "min_y", "max_y", "min_z", "max_z"):
            self.assertEqual(out[key], toml_value("crop_box_filter", key), key)
        # the system's own box (not the port's default of 5 m)
        self.assertEqual((out["min_x"], out["max_x"], out["min_y"], out["max_y"]), (-3.0, 3.0, -1.5, 1.5))
        self.assertIs(out["negative"], True)

    def test_values_are_those_of_the_file_of_the_system_not_of_the_port(self):
        out = params.translate(CONFIG / "ekf_localizer.toml", params.MAPPINGS["ekf_localizer"])
        self.assertEqual(out["pose_measurement.max_pose_queue_size"], 32)
        self.assertEqual(out["twist_measurement.max_twist_queue_size"], 32)
        self.assertEqual(out["node.predict_frequency"], 50.0)


class Failing(unittest.TestCase):
    def write(self, text):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "node.toml"
        path.write_text(text)
        return path

    def test_unknown_toml_key_fails(self):
        path = self.write("min_x = -1.0\nnot_a_parameter = 3\n")
        with self.assertRaises(KeyError) as caught:
            params.translate(path, params.MAPPINGS["crop_box_filter"])
        self.assertIn("not_a_parameter", str(caught.exception))

    def test_unknown_key_in_a_table_names_the_whole_path(self):
        path = self.write("[log]\nlevel = \"info\"\nmystery = 1\n")
        with self.assertRaises(KeyError) as caught:
            params.translate(path, params.MAPPINGS["crop_box_filter"])
        self.assertIn("log.mystery", str(caught.exception))

    def test_unknown_key_of_an_included_file_fails_too(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        base = Path(directory.name)
        (base / "port.toml").write_text("min_x = -5.0\nfrom_the_port = true\n")
        (base / "node.toml").write_text('include = ["port.toml"]\nmin_x = -3.0\n')
        with self.assertRaises(KeyError) as caught:
            params.translate(base / "node.toml", params.MAPPINGS["crop_box_filter"])
        self.assertIn("from_the_port", str(caught.exception))

    def test_include_is_resolved_and_the_file_wins(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        base = Path(directory.name)
        (base / "port.toml").write_text("min_x = -5.0\nmax_x = 5.0\n[sub]\na = 1\nb = 2\n")
        (base / "node.toml").write_text('include = ["port.toml"]\nmin_x = -3.0\n[sub]\nb = 3\n')
        merged = params.load_toml(base / "node.toml")
        self.assertEqual(merged, {"min_x": -3.0, "max_x": 5.0, "sub": {"a": 1, "b": 3}})


class Nodes(unittest.TestCase):
    def test_the_toml_node_name_is_the_nodes_key_and_the_launch_name(self):
        # the name a Hypha node has (`[node] name`), the key of params.NODES (the ROS 2 parameter file's node) and the name stack.launch.py gives the ROS 2 node (the keys of
        # topics.NODE, which it iterates) are one: the comparison pairs the two sides by that name
        self.assertEqual(sorted(topics.NODE), sorted(NODES))
        listed = [line.split()[0] for line in (HYPHA / "nodes.txt").read_text().splitlines() if line.strip() and not line.startswith("#")]
        self.assertEqual(sorted(listed), sorted(NODES))
        for name in NODES:
            with self.subTest(node=name):
                self.assertEqual(params.load_toml(CONFIG / f"{name}.toml")["node"]["name"], name)
                self.assertIn(name, params.NODES)
        for copy in ("shape_estimation", "ekf_localizer"):  # the two copies of the Hypha side are run in place of the system's file
            with self.subTest(copy=copy):
                self.assertEqual(params.load_toml(HYPHA / f"{copy}.toml")["node"]["name"], copy)

    def test_every_node_has_a_mapping(self):
        self.assertEqual(sorted(params.NODES), sorted(NODES))
        for name in NODES:
            with self.subTest(node=name):
                out = params.translate_node(name, CONFIG)
                self.assertTrue(out, name)

    def test_every_toml_key_of_every_node_is_mapped_or_named_as_hypha_only(self):
        # translate() fails on an unmapped key; this also checks that the mapping holds no entry of a key that does not exist
        # (a stale entry would hide a rename of the port's parameter)
        for name in NODES:
            with self.subTest(node=name):
                keys = {params.key_text(path) for path, _ in params.leaves(params.load_toml(CONFIG / params.NODES[name].toml))}
                for entry in params.NODES[name].mapping:
                    if entry.endswith(".*"):
                        self.assertTrue(any(k.startswith(entry[:-1]) for k in keys), f"{name}: {entry}")
                    else:
                        self.assertIn(entry, keys, f"{name}: stale mapping entry {entry}")

    def test_hypha_only_keys_do_not_reach_ros(self):
        for name in NODES:
            out = params.translate_node(name, CONFIG)
            for key in out:
                if name == "lvx_client" and key == "tf_topic":
                    continue  # the adapter's own parameter: the topic of its (disabled) tf output
                for hypha_only in ("tf_topic", "output_max_bytes", "cloud_max_bytes", "silence_ms", "stagnation_ms"):
                    self.assertNotIn(hypha_only, key.split("."), f"{name}: {key}")

    def test_renamed_vehicle_parameters_of_the_ground_filter(self):
        out = params.translate_node("ground_filter", CONFIG)
        self.assertEqual(out["wheel_base"], 2.74)
        self.assertEqual(out["vehicle_height"], 2.5)
        self.assertNotIn("wheel_base_m", out)

    def test_tracker_channel_and_flat_flags(self):
        out = params.translate_node("multi_object_tracker", CONFIG)
        self.assertEqual(out["input/detection01/channel"], "lidar_clustering")
        for number in range(2, 13):
            self.assertEqual(out[f"input/detection{number:02d}/channel"], "none")
        self.assertEqual(out["input_channels.lidar_clustering.associator_type"], "polar")
        self.assertIs(out["input_channels.lidar_clustering.flags.can_spawn_new_tracker"], True)
        self.assertEqual(out["input_channels.lidar_clustering.optional.short_name"], "Lcl")
        # the system turns the motion of the unknown on (multi_object_tracker.toml)
        self.assertIs(out["tracker_configs.polygon_tracker.enable_motion_output.unknown"], True)
        self.assertEqual(out["tracker_assignment.polygon.unknown.create"], "polygon_tracker")
        self.assertEqual(out["tracker_assignment.cylinder.unknown.create"], "null")

    def test_adapters_get_the_topics_of_the_ports_as_parameters(self):
        out = params.translate_node("lvx_client", CONFIG)
        self.assertEqual(out["input_gsof_49_topic"], "/lvx_client/gsof/ins_solution_49")
        self.assertEqual(out["navsat_topic"], "/applanix/lvx_client/gnss/fix")
        self.assertEqual(out["child_frame"], "gnss_ins_link")
        for off in ("odom_topic", "imu_topic", "gsof_49_topic", "gsof_50_topic", "tf_topic"):
            self.assertEqual(out[off], "", off)
        self.assertIs(out["publish_gsof_msgs"], False)
        init = params.translate_node("isuzu_initializer", CONFIG)
        self.assertEqual(init["activate_ekf_service"], "/localization/pose_twist_fusion_filter/trigger_node_srv")
        self.assertEqual(init["initialpose_topic"], "/initialpose")

    def test_map_projection_loader_gives_upstream_its_required_empty_lanelet_path(self):
        out = params.translate_node("map_projection_loader", CONFIG)
        self.assertEqual(out["map_projector_info_path"], "config/map_projector_info.yaml")
        self.assertEqual(out["lanelet2_map_path"], "")


class Output(unittest.TestCase):
    def test_yaml_is_ros_form(self):
        text = params.to_yaml({"a.b": 1, "a.c": 2.0, "d": "none", "e": True, "f": 1e-05, "g": []})
        self.assertTrue(text.startswith('"/**":\n  ros__parameters:\n'), text)
        # strings are quoted ("none", "null" and "map" must not turn into other types), floats keep their dot
        self.assertIn('d: "none"', text)
        self.assertIn("c: 2.0", text)
        self.assertIn("f: 1.0e-05", text)
        self.assertIn("e: true", text)

    def test_yaml_round_trips_through_a_yaml_parser(self):
        try:
            import yaml
        except ImportError:
            self.skipTest("no PyYAML")
        for name in NODES:
            flat = params.translate_node(name, CONFIG)
            loaded = yaml.safe_load(params.to_yaml(flat))["/**"]["ros__parameters"]
            self.assertEqual(params.flatten(loaded), flat, name)

    def test_cli_writes_one_file_per_node(self):
        with tempfile.TemporaryDirectory() as out:
            self.assertEqual(params.main([str(CONFIG), out]), 0)
            self.assertEqual(sorted(p.name for p in Path(out).iterdir()), sorted(f"{n}.param.yaml" for n in NODES))

    def test_table_names_the_defaults_and_what_ros_does_beyond_the_port(self):
        table = params.table(CONFIG, upstream=None)
        self.assertIn("| crop_box_filter |", table)
        self.assertIn("ROS 2 does beyond the port", table)
        self.assertIn("debug/processing_time_ms", table)


class Launch(unittest.TestCase):
    """The topics of the launch file (ros2/launch/topics.py) are the topics of the TOML files of the Hypha system."""

    # (node, topic of the system's TOML) -> the topic of the comparison's copy of the file (compare/autoware/hypha), and why
    COPIES = {
        ("shape_estimation", "/perception/object_recognition/detection/clustering/camera_lidar_fusion/clusters"):
            ("/perception/object_recognition/detection/clustering/objects_with_feature",
             "the fusion is not in the stack: the clusters go straight to the shape estimation"),
        ("ekf_localizer", "/localization/pose_twist_fusion_filter/kinematic_state"):
            ("/localization/kinematic_state",
             "the topic the stack is read on (autoware_launch's name after the stop filter)"),
    }
    # topics of the ports that are not a remap of the launch
    NOT_A_REMAP = ("/diagnostics", "/tf", "/map/map_projector_info")

    def toml_topics(self, name, directory=HYPHA):
        """The topics of the Hypha side's file of the node: its copy in compare/autoware/hypha, else the system's."""
        path = directory / f"{name}.toml"
        merged = params.load_toml(path if path.exists() else CONFIG / f"{name}.toml")
        out = set()
        for path, value in params.leaves(merged):
            if path[:1] != ("ports",) or path[-1] != "topic":
                continue
            if value.startswith("~") or value in self.NOT_A_REMAP or "/debug/" in value:
                continue  # debug topics: upstream's relative names, in autoware_launch's namespaces
            if value.endswith("/reply"):
                continue  # a service of ROS 2 is named by its request topic
            out.add(value[: -len("/request")] if value.endswith("/request") else value)
        return out

    def wired(self, name):
        return {to for _from, to in topics.NODE[name][1]}

    def test_the_launch_wires_the_topics_of_the_toml_and_no_others(self):
        for name in NODES:
            if name in ("lvx_client", "isuzu_initializer"):
                continue  # their topics are parameters (translate gives them)
            self.assertEqual(self.wired(name), self.toml_topics(name), name)

    def test_the_copies_differ_from_the_system_in_those_topics_only(self):
        copies = sorted(p.stem for p in HYPHA.glob("*.toml"))
        self.assertEqual(copies, sorted({name for name, _topic in self.COPIES}))
        for name in copies:
            system = dict(params.leaves(params.load_toml(CONFIG / f"{name}.toml")))
            copy = dict(params.leaves(params.load_toml(HYPHA / f"{name}.toml")))
            self.assertEqual(system.keys(), copy.keys(), name)
            changed = {k for k in system if system[k] != copy[k]}
            expected = {(topic, instead): why for (n, topic), (instead, why) in self.COPIES.items() if n == name}
            self.assertEqual({(system[k], copy[k]) for k in changed}, set(expected),
                             f"{name}: the copy differs from the system's file in other topics than " + "; ".join(f"{t} -> {i} ({w})" for (t, i), w in expected.items()))
            # every other value, the parameters of the algorithm, is the system's own (and the ROS 2 side is made from the system's file)
            self.assertTrue(all(k[:1] == ("ports",) and k[-1] == "topic" for k in changed), name)
            self.assertEqual(params.translate_node(name, HYPHA), params.translate_node(name, CONFIG), name)

    def test_the_stack_is_the_twelve_nodes_of_nodes_txt(self):
        lines = [l.split() for l in (HYPHA / "nodes.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]
        self.assertEqual(sorted(l[0] for l in lines), sorted(NODES))
        for line in lines:
            self.assertEqual(len(line), 3, line)
            name, _executable, config = line
            path = ROOT / config
            self.assertTrue(path.is_file(), config)
            self.assertEqual(path.stem, name)
            # a copy of the comparison where the wiring differs, the system's file elsewhere
            self.assertEqual(config.startswith("compare/autoware/hypha/"), (HYPHA / f"{name}.toml").exists(), name)

    def test_nodes_txt_is_the_node_table_of_params_py(self):
        # run_stack.sh starts the nodes of nodes.txt, the ROS 2 launch and verify_params.py use params.NODES: the two lists must be the same set, not only the same number
        names = [l.split()[0] for l in (HYPHA / "nodes.txt").read_text().splitlines() if l.strip() and not l.startswith("#")]
        self.assertEqual(len(names), len(set(names)))
        self.assertEqual(set(names), set(params.NODES))

    def test_the_two_topics_of_the_plan_exist(self):
        everything = {to for node in topics.NODE for _f, to in topics.NODE[node][1]}
        self.assertIn("/perception/object_recognition/tracking/objects", everything)
        self.assertIn("/localization/kinematic_state", everything)

    def test_composed_nodes_are_nodes_of_the_table(self):
        for name in topics.COMPOSED:
            self.assertTrue(params.NODES[name].plugin, name)
        self.assertTrue(set(topics.INTRA_PROCESS) <= set(topics.COMPOSED))
        # the strongest configuration: the six perception nodes, in one container, intra-process on all but the listed refusals
        self.assertEqual(len(topics.COMPOSED), 6)
        self.assertEqual(set(topics.COMPOSED) - set(topics.NO_INTRA_PROCESS), set(topics.INTRA_PROCESS))
        for name in ("map_projection_loader", "lvx_client", "gnss_poser", "gyro_odometer", "ekf_localizer", "isuzu_initializer"):
            self.assertNotIn(name, topics.COMPOSED)


if __name__ == "__main__":
    unittest.main()
