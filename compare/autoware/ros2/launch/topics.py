"""The topics of the ROS 2 stack: node -> (namespace, remaps). Plain Python: stack.launch.py and test_params.py read it.

The relative names are the node's own (upstream's code), the targets the topics of the TOML files of the Hypha system
(systems/autoware/config; test_params.py compares the two sides). The namespaces are autoware_launch's where the debug topics of
upstream (relative names, `debug/...`) then land on the names of the TOML files.
"""

# layout:=composable: the six perception nodes in ONE component_container_mt, use_intra_process_comms on every one (the strongest ROS 2
# configuration). autoware_launch 0.53.1 (5214c4e855dc4ba6b58f0ccd3ae318a5a0f44c4d) is the reference this extends: it loads only the crop box, the
# ground filter (intra-process on) and the cluster (intra-process off) into pointcloud_container, and runs shape estimation, feature remover and
# tracker as processes. A component that refused intra-process would stay in the container with it off and be listed in NO_INTRA_PROCESS.
COMPOSED = ("crop_box_filter", "ground_filter", "voxel_grid_based_euclidean_cluster", "shape_estimation",
            "detected_object_feature_remover", "multi_object_tracker")
NO_INTRA_PROCESS = ()
INTRA_PROCESS = tuple(n for n in COMPOSED if n not in NO_INTRA_PROCESS)

PERCEPTION = "/perception/object_recognition/detection/clustering"
CLOUD = "/sensing/lidar/concatenated/pointcloud"
CROPPED = "/sensing/lidar/self_cropped/pointcloud"
OBSTACLES = "/perception/obstacle_segmentation/pointcloud"
EKF = "/localization/pose_twist_fusion_filter"
TWIST = "/localization/twist_estimator"

# node -> (namespace, [(from, to)])
NODE = {
    "crop_box_filter": ("/", [
        ("input", CLOUD), ("output", CROPPED), ("~/crop_box_polygon", "/sensing/lidar/self_cropped/crop_box_polygon")]),
    "ground_filter": ("/", [("input", CROPPED), ("output", OBSTACLES)]),
    "voxel_grid_based_euclidean_cluster": (PERCEPTION, [
        ("input", OBSTACLES), ("output", f"{PERCEPTION}/objects_with_feature")]),
    # the clusters go to the shape estimation directly: the Hypha side wires its shape estimation the same (the fusion is not in the stack)
    "shape_estimation": (f"{PERCEPTION}/shape_estimation", [
        ("input", f"{PERCEPTION}/objects_with_feature"), ("objects", f"{PERCEPTION}/shape_estimation/objects")]),
    "detected_object_feature_remover": ("/", [
        ("~/input", f"{PERCEPTION}/shape_estimation/objects"), ("~/output", f"{PERCEPTION}/objects")]),
    "multi_object_tracker": ("/", [
        ("~/input/detection01/objects", f"{PERCEPTION}/objects"),
        ("~/output/objects", "/perception/object_recognition/tracking/objects")]),
    "map_projection_loader": ("/", []),
    "lvx_client": ("/", []),
    "gnss_poser": ("/", [
        ("fix", "/applanix/lvx_client/gnss/fix"), ("autoware_orientation", "/applanix/lvx_client/autoware_orientation"),
        ("gnss_pose", "/sensing/gnss/pose"), ("gnss_pose_cov", "/sensing/gnss/pose_with_covariance"),
        ("gnss_fixed", "/sensing/gnss/is_fixed")]),
    "gyro_odometer": ("/", [
        ("vehicle/twist_with_covariance", "/applanix/lvx_client/twist_with_covariance"), ("imu", "/sensing/imu/imu_data"),
        ("twist_raw", f"{TWIST}/twist_raw"), ("twist_with_covariance_raw", f"{TWIST}/twist_with_covariance_raw"),
        ("twist", f"{TWIST}/twist"), ("twist_with_covariance", f"{TWIST}/twist_with_covariance")]),
    "ekf_localizer": (EKF, [
        ("in_pose_with_covariance", "/sensing/gnss/pose_with_covariance"),
        ("in_twist_with_covariance", f"{TWIST}/twist_with_covariance"),
        ("initialpose", "/initialpose"), ("trigger_node_srv", f"{EKF}/trigger_node_srv"),
        # the name that autoware_launch's stop filter gives it, and the one the stack of the comparison is read on (the plan's
        # /localization/kinematic_state); the TOML of Hypha's EKF names it .../pose_twist_fusion_filter/kinematic_state
        ("ekf_odom", "/localization/kinematic_state"),
        ("ekf_pose", f"{EKF}/pose"), ("ekf_pose_with_covariance", f"{EKF}/pose_with_covariance"),
        ("ekf_twist", f"{EKF}/twist"), ("ekf_twist_with_covariance", f"{EKF}/twist_with_covariance"),
        ("estimated_yaw_bias", f"{EKF}/estimated_yaw_bias"),
        ("ekf_biased_pose", f"{EKF}/biased_pose"), ("ekf_biased_pose_with_covariance", f"{EKF}/biased_pose_with_covariance")]),
    "isuzu_initializer": ("/", []),
}

