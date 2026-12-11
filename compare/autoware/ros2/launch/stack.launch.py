"""The Autoware stack of the comparison on ROS 2, in two layouts.

    ros2 launch /repo/compare/autoware/ros2/launch/stack.launch.py layout:=composable|multiprocess params:=<dir of params.py's files>

Twelve nodes (compare/autoware/params.py has the list): crop_box_filter, ground_filter, voxel_grid_based_euclidean_cluster,
shape_estimation, detected_object_feature_remover, multi_object_tracker; map_projection_loader, lvx_client (replay adapter),
gnss_poser, gyro_odometer, ekf_localizer, isuzu_initializer (adapter). The clusters go straight to the shape estimation (no camera, no
fusion). Every node has use_sim_time: true, the adapters too.

layout:=multiprocess  every node is a process of its own, as on Hypha.
layout:=composable    the perception nodes that autoware_launch (release 0.53.1, commit 5214c4e855dc4ba6b58f0ccd3ae318a5a0f44c4d) loads into
                      `pointcloud_container` are components of one `component_container_mt` here: the crop box and the ground filter
                      (ground_segmentation_rule_based.launch.xml, with use_intra_process_comms), and the voxel grid based euclidean cluster
                      (euclidean_cluster's voxel_grid_based_euclidean_cluster.launch.py, loaded by LoadComposableNodes without the
                      intra-process flag, so it is not). The shape estimation, the feature remover and the tracker are plain nodes there, and
                      so is all of localization, in both layouts. `intra_process_cluster:=true` also sets the flag on the cluster (not what
                      autoware_launch does).

The parameters of a node: upstream's own files first (what the port does not have stays at upstream's default), then
<params>/<node>.param.yaml (the values of the TOML files), then use_sim_time. The topics are the names of the TOML files of the Hypha
system (a test of test_params.py checks them), except where the comment says otherwise.

The RMW and the Cyclone configuration are the environment's: RMW_IMPLEMENTATION=rmw_cyclonedds_cpp and CYCLONEDDS_URI=file://.../cyclonedds.xml.
"""
import sys
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))
sys.path.insert(0, str(Path(__file__).resolve().parent))
import params as spec_table  # noqa: E402  (compare/autoware/params.py: the table of nodes; no TOML is read here)
from topics import COMPOSED, INTRA_PROCESS, NODE  # noqa: E402

# autoware_launch: the autoware_launch/launch/pointcloud_container.launch.py of use_multithread (component_container_mt)
CONTAINER = {"name": "pointcloud_container", "package": "rclcpp_components", "executable": "component_container_mt"}

# Where a node runs: the paths of the TOML files are relative to systems/autoware (map_projector_info_path)
WORKING_DIRECTORY = "/repo/systems/autoware"


def parameters_of(name, params_dir):
    """upstream's files, then the translated TOML, then use_sim_time"""
    files = []
    for package, file in spec_table.NODES[name].upstream:
        files.append(str(Path(get_package_share_directory(package)) / "config" / file))
    files.append(str(Path(params_dir) / f"{name}.param.yaml"))
    return [*files, {"use_sim_time": True}]


def launch_setup(context):
    layout = LaunchConfiguration("layout").perform(context)
    params_dir = LaunchConfiguration("params").perform(context)
    intra_all = LaunchConfiguration("intra_process_cluster").perform(context) == "true"
    if layout not in ("composable", "multiprocess"):
        raise RuntimeError(f"layout:={layout}: composable or multiprocess")
    if not Path(params_dir).is_dir():
        raise RuntimeError(f"params:={params_dir} is not a directory (compare/autoware/params.py <config dir> <out dir> writes it)")
    cwd = WORKING_DIRECTORY if Path(WORKING_DIRECTORY).is_dir() else None

    actions = []
    composed = []
    for name, spec in spec_table.NODES.items():
        namespace, remaps = NODE[name]
        if layout == "composable" and name in COMPOSED:
            extra = {"use_intra_process_comms": True} if (name in INTRA_PROCESS or intra_all) else {}
            composed.append(ComposableNode(
                package=spec.package, plugin=spec.plugin, name=name, namespace=namespace,
                parameters=parameters_of(name, params_dir), remappings=remaps, extra_arguments=[extra] if extra else []))
            continue
        actions.append(Node(
            package=spec.package, executable=spec.executable, name=name, namespace=namespace,
            parameters=parameters_of(name, params_dir), remappings=remaps, output="screen",
            # map_projection_loader's path is relative to systems/autoware, as on Hypha
            cwd=cwd if name == "map_projection_loader" else None))
    if composed:
        actions.insert(0, ComposableNodeContainer(
            name=CONTAINER["name"], namespace="/", package=CONTAINER["package"], executable=CONTAINER["executable"],
            composable_node_descriptions=composed, parameters=[{"use_sim_time": True}], output="screen"))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("layout", default_value="composable", description="composable or multiprocess"),
        DeclareLaunchArgument("params", description="directory of the <node>.param.yaml files of compare/autoware/params.py"),
        DeclareLaunchArgument("intra_process_cluster", default_value="false",
                              description="also set use_intra_process_comms on the cluster (autoware_launch does not)"),
        OpaqueFunction(function=launch_setup),
    ])
