"""Fail-closed C32+H30 offline Cartographer mapping entry point."""

import importlib.util
import math
from pathlib import Path
import re
import shutil
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


_TOKEN_PATTERN = re.compile(r"@[A-Z0-9_]+@")
_CANDIDATE_PATTERN = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]*")


def _load_localization_contract_module():
    path = Path(__file__).with_name("frozen_map_localization.launch.py")
    spec = importlib.util.spec_from_file_location("tjy_frozen_localization_contract", path)
    module = importlib.util.module_from_spec(spec)
    if spec.loader is None:
        raise RuntimeError("cannot load frozen-map contract module")
    spec.loader.exec_module(module)
    return module


def _vector3(parent: dict, key: str, path: str) -> tuple:
    value = parent.get(key)
    if not isinstance(value, list) or len(value) != 3:
        raise RuntimeError(f"{path}.{key} must contain three values")
    result = tuple(float(item) for item in value)
    if not all(math.isfinite(item) for item in result):
        raise RuntimeError(f"{path}.{key} must contain finite values")
    return result


def _resolve_mapping_contract(
    mission_filename: str, sensor_filename: str, vehicle_filename: str
) -> dict:
    shared = _load_localization_contract_module()
    contract = shared._resolve_runtime_contract(
        mission_filename, sensor_filename, vehicle_filename
    )
    mission_path = Path(mission_filename).resolve(strict=True)
    sensor_path = Path(sensor_filename).resolve(strict=True)
    vehicle_path = Path(vehicle_filename).resolve(strict=True)
    mission = shared._load_yaml(mission_path, "mission_config")
    sensors = shared._load_yaml(sensor_path, "sensor_config")
    vehicle = shared._load_yaml(vehicle_path, "vehicle_config")

    mapping = shared._mapping(mission, "mapping_2d", "mission")
    expected = {
        "implementation": "cartographer_ros_2d_offline",
        "sensor_profile": "c32_laserscan_and_h30_conditioned_imu",
        "promotion_policy": "manifest_hash_review_then_mission_switch",
        "cartographer_parameter_source": (
            "localization_cartographer_without_pure_localization_trimmer"
        ),
    }
    for key, value in expected.items():
        if mapping.get(key) != value:
            raise RuntimeError(f"mission.mapping_2d.{key} changed")
    use_bag_transforms = shared._boolean(
        mapping, "use_bag_transforms", "mission.mapping_2d"
    )
    if use_bag_transforms:
        raise RuntimeError("offline mapping must use reviewed YAML transforms")

    candidate_relative = mapping.get("candidate_output_directory")
    if candidate_relative != "maps/candidates":
        raise RuntimeError("mapping candidates must not write directly into maps/active")
    candidate_directory = (contract["workspace_root"] / candidate_relative).resolve()
    try:
        candidate_directory.relative_to(contract["workspace_root"])
    except ValueError as error:
        raise RuntimeError("candidate output directory escapes the workspace") from error

    c32 = shared._mapping(sensors, "c32", "sensors")
    h30 = shared._mapping(sensors, "h30_imu", "sensors")
    if h30.get("role") != "localization_and_motion_feedback":
        raise RuntimeError("H30 localization/mapping role changed")
    olei = shared._mapping(sensors, "olei_near_field", "sensors")
    if olei.get("localization_source") is not False:
        raise RuntimeError("OLEI cannot become a mapping source")
    olei_topics = {
        item.get("topic") for item in olei.get("sensors", []) if isinstance(item, dict)
    }
    if contract["scan_topic"] in olei_topics or contract["imu_topic"] in olei_topics:
        raise RuntimeError("C32/H30 mapping topics collide with an OLEI topic")

    base_frame = shared._frame(
        shared._mapping(vehicle, "frames", "vehicle").get("base"),
        "vehicle.frames.base",
    )
    c32_xyz = _vector3(c32, "base_xyz_m", "sensors.c32")
    c32_rpy = _vector3(c32, "base_rpy_rad", "sensors.c32")
    h30_xyz = _vector3(h30, "base_xyz_m", "sensors.h30_imu")
    h30_rpy = _vector3(h30, "base_rpy_rad", "sensors.h30_imu")
    contract.update({
        "base_frame": base_frame,
        # c32_ground_scan is the accepted ground projection: x/y/yaw follow
        # the C32 extrinsic while z is the base ground plane.
        "scan_xyz": (c32_xyz[0], c32_xyz[1], 0.0),
        "scan_rpy": c32_rpy,
        "imu_xyz": h30_xyz,
        "imu_rpy": h30_rpy,
        "use_bag_transforms": use_bag_transforms,
        "candidate_directory": candidate_directory,
        "olei_topics": olei_topics,
    })
    return contract


def _render_template(template_text: str, values: dict, shared) -> str:
    tokens = set(_TOKEN_PATTERN.findall(template_text))
    expected = {f"@{key}@" for key in values}
    if tokens != expected:
        raise RuntimeError(
            f"template token mismatch missing={sorted(expected - tokens)} "
            f"unknown={sorted(tokens - expected)}"
        )
    rendered = template_text
    for key, value in values.items():
        token = f"@{key}@"
        if token not in rendered:
            raise RuntimeError(f"template token {token} is missing")
        rendered = rendered.replace(token, shared._lua(value))
    return rendered


def _render_mapping_configuration(template_text: str, contract: dict) -> str:
    shared = _load_localization_contract_module()
    names = (
        "provide_odom_frame", "publish_frame_projected_to_2d", "publish_tracked_pose",
        "use_pose_extrapolator", "use_odometry", "use_imu_data",
        "rangefinder_sampling_ratio", "imu_sampling_ratio", "num_background_threads",
        "lookup_transform_timeout_s", "submap_publish_period_s", "pose_publish_period_s",
        "trajectory_publish_period_s", "min_range_m", "max_range_m", "min_z_m",
        "max_z_m", "missing_data_ray_length_m", "num_accumulated_range_data",
        "voxel_filter_size_m", "use_online_correlative_scan_matching",
        "linear_search_window_m", "angular_search_window_rad", "motion_filter_max_time_s",
        "motion_filter_max_distance_m", "motion_filter_max_angle_rad",
        "submap_num_range_data", "submap_resolution_m", "optimize_every_n_nodes",
        "constraint_sampling_ratio", "global_sampling_ratio", "constraint_min_score",
        "global_localization_min_score",
    )
    values = {
        "MAP_FRAME": contract["map_frame"],
        "TRACKING_FRAME": contract["tracking_frame"],
        "PUBLISHED_FRAME": contract["published_frame"],
        "ODOM_FRAME": contract["odom_frame"],
    }
    values.update({name.upper(): contract[name] for name in names})
    return _render_template(template_text, values, shared)


def _render_mapping_urdf(template_text: str, contract: dict) -> str:
    shared = _load_localization_contract_module()
    scan_xyz = contract["scan_xyz"]
    scan_rpy = contract["scan_rpy"]
    imu_xyz = contract["imu_xyz"]
    imu_rpy = contract["imu_rpy"]
    values = {
        "BASE_FRAME": contract["base_frame"],
        "SCAN_FRAME": contract["scan_frame"],
        "IMU_FRAME": contract["tracking_frame"],
        "SCAN_X": scan_xyz[0], "SCAN_Y": scan_xyz[1], "SCAN_Z": scan_xyz[2],
        "SCAN_ROLL": scan_rpy[0], "SCAN_PITCH": scan_rpy[1], "SCAN_YAW": scan_rpy[2],
        "IMU_X": imu_xyz[0], "IMU_Y": imu_xyz[1], "IMU_Z": imu_xyz[2],
        "IMU_ROLL": imu_rpy[0], "IMU_PITCH": imu_rpy[1], "IMU_YAW": imu_rpy[2],
    }
    return _render_template(template_text, values, shared)


def _validate_rosbag2(bag_directory: str, contract: dict) -> Path:
    if "," in bag_directory:
        raise RuntimeError("exactly one rosbag2 directory is admitted")
    bag = Path(bag_directory).resolve(strict=True)
    if not bag.is_dir():
        raise RuntimeError("bag_directory must be a rosbag2 directory")
    metadata_path = bag / "metadata.yaml"
    if not metadata_path.is_file():
        raise RuntimeError("bag_directory has no metadata.yaml")
    with metadata_path.open("r", encoding="utf-8") as stream:
        metadata = yaml.safe_load(stream)
    information = (
        metadata.get("rosbag2_bagfile_information")
        if isinstance(metadata, dict) else None
    )
    topics = (
        information.get("topics_with_message_count")
        if isinstance(information, dict) else None
    )
    if not isinstance(topics, list):
        raise RuntimeError("rosbag2 metadata topic inventory is missing")
    relative_files = information.get("relative_file_paths")
    if not isinstance(relative_files, list) or not relative_files:
        raise RuntimeError("rosbag2 metadata has no storage files")
    for relative in relative_files:
        if (
            not isinstance(relative, str)
            or Path(relative).is_absolute()
            or ".." in Path(relative).parts
        ):
            raise RuntimeError("rosbag2 storage path must stay inside the bag directory")
        if not (bag / relative).is_file():
            raise RuntimeError(f"rosbag2 storage file is missing: {relative}")
    types = {}
    counts = {}
    for item in topics:
        topic = item.get("topic_metadata") if isinstance(item, dict) else None
        if isinstance(topic, dict):
            name = topic.get("name")
            if name in types:
                raise RuntimeError(f"duplicate rosbag2 topic metadata: {name}")
            types[name] = topic.get("type")
            counts[name] = item.get("message_count")
    required = {
        contract["scan_topic"]: "sensor_msgs/msg/LaserScan",
        contract["imu_topic"]: "sensor_msgs/msg/Imu",
    }
    for topic, expected_type in required.items():
        if types.get(topic) != expected_type:
            raise RuntimeError(f"rosbag2 requires {topic} with type {expected_type}")
        if not isinstance(counts.get(topic), int) or counts[topic] <= 0:
            raise RuntimeError(f"rosbag2 requires at least one message on {topic}")
    return bag


def _candidate_output(contract: dict, candidate_name: str) -> Path:
    if _CANDIDATE_PATTERN.fullmatch(candidate_name) is None:
        raise RuntimeError("candidate_name must use letters, numbers, '_' or '-'")
    output = contract["candidate_directory"] / f"{candidate_name}.pbstream"
    if output.exists():
        raise RuntimeError("candidate pbstream already exists; overwrite is prohibited")
    return output


def _enabled(value: str) -> bool:
    return _load_localization_contract_module()._enabled(value)


def _launch_setup(context):
    if not _enabled(LaunchConfiguration("start_mapping").perform(context)):
        return []
    contract = _resolve_mapping_contract(
        LaunchConfiguration("mission_config").perform(context),
        LaunchConfiguration("sensor_config").perform(context),
        LaunchConfiguration("vehicle_config").perform(context),
    )
    bag = _validate_rosbag2(LaunchConfiguration("bag_directory").perform(context), contract)
    output = _candidate_output(
        contract, LaunchConfiguration("candidate_name").perform(context)
    )
    output.parent.mkdir(parents=True, exist_ok=True)

    package_share = Path(get_package_share_directory("tjy_forklift_localization"))
    generated_directory = Path(tempfile.mkdtemp(prefix="tjy_forklift_mapping_"))
    lua_name = "forklift_2d_mapping.lua"
    urdf_path = generated_directory / "forklift_2d_mapping.urdf"
    (generated_directory / lua_name).write_text(
        _render_mapping_configuration(
            (package_share / "config" / "forklift_2d_mapping.lua.in").read_text(
                encoding="utf-8"
            ),
            contract,
        ),
        encoding="utf-8",
    )
    urdf_path.write_text(
        _render_mapping_urdf(
            (package_share / "config" / "forklift_2d_mapping.urdf.in").read_text(
                encoding="utf-8"
            ),
            contract,
        ),
        encoding="utf-8",
    )

    offline = Node(
        package="cartographer_ros",
        executable="cartographer_offline_node",
        name="forklift_cartographer_offline_mapping",
        output="screen",
        parameters=[{"use_sim_time": True}],
        arguments=[
            "-configuration_directory", str(generated_directory),
            "-configuration_basenames", lua_name,
            "-urdf_filenames", str(urdf_path),
            "-bag_filenames", str(bag),
            "-use_bag_transforms", "true" if contract["use_bag_transforms"] else "false",
            "-save_state_filename", str(output),
        ],
        remappings=[
            ("scan", contract["scan_topic"]),
            ("imu", contract["imu_topic"]),
        ],
        on_exit=Shutdown(reason="offline mapping finished"),
    )

    def _cleanup(_context):
        shutil.rmtree(generated_directory, ignore_errors=True)
        return []

    return [
        offline,
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_cleanup)])),
    ]


def generate_launch_description():
    config_share = Path(get_package_share_directory("tjy_forklift_config")) / "config"
    return LaunchDescription([
        DeclareLaunchArgument("start_mapping", default_value="false"),
        DeclareLaunchArgument("bag_directory", default_value=""),
        DeclareLaunchArgument("candidate_name", default_value=""),
        DeclareLaunchArgument(
            "mission_config", default_value=str(config_share / "mission.yaml")
        ),
        DeclareLaunchArgument(
            "sensor_config", default_value=str(config_share / "sensors.yaml")
        ),
        DeclareLaunchArgument(
            "vehicle_config", default_value=str(config_share / "vehicle.yaml")
        ),
        OpaqueFunction(function=_launch_setup),
    ])
