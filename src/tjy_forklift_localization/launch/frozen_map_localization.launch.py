"""Fail-closed frozen-map localization launch.

Importing this module and the default launch path create no ROS node. An
explicit ``start_localization:=true`` resolves runtime values from the three
authoritative V2 YAML files and generates the Cartographer Lua input.
"""

import hashlib
import math
from pathlib import Path
import re
import shutil
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessStart, OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


_TOKEN_PATTERN = re.compile(r"@[A-Z0-9_]+@")


def _inside(path: Path, root: Path, label: str) -> Path:
    resolved = path.resolve(strict=True)
    try:
        resolved.relative_to(root)
    except ValueError as error:
        raise RuntimeError(f"{label} must remain inside the V2 workspace") from error
    if not resolved.is_file():
        raise RuntimeError(f"{label} must be a regular file")
    return resolved


def _digest(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def _load_yaml(path: Path, label: str) -> dict:
    with path.open("r", encoding="utf-8") as stream:
        value = yaml.safe_load(stream)
    if not isinstance(value, dict) or value.get("schema_version") != 1:
        raise RuntimeError(f"{label} has an unsupported schema")
    return value


def _mapping(parent: dict, key: str, path: str) -> dict:
    value = parent.get(key)
    if not isinstance(value, dict):
        raise RuntimeError(f"{path}.{key} must be a mapping")
    return value


def _boolean(parent: dict, key: str, path: str) -> bool:
    value = parent.get(key)
    if not isinstance(value, bool):
        raise RuntimeError(f"{path}.{key} must be boolean")
    return value


def _number(parent: dict, key: str, path: str) -> float:
    value = parent.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RuntimeError(f"{path}.{key} must be numeric")
    result = float(value)
    if not math.isfinite(result):
        raise RuntimeError(f"{path}.{key} must be finite")
    return result


def _positive(parent: dict, key: str, path: str) -> float:
    value = _number(parent, key, path)
    if value <= 0.0:
        raise RuntimeError(f"{path}.{key} must be positive")
    return value


def _positive_integer(parent: dict, key: str, path: str) -> int:
    value = parent.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise RuntimeError(f"{path}.{key} must be a positive integer")
    return value


def _ratio(parent: dict, key: str, path: str) -> float:
    value = _positive(parent, key, path)
    if value > 1.0:
        raise RuntimeError(f"{path}.{key} must be in (0, 1]")
    return value


def _score(parent: dict, key: str, path: str) -> float:
    value = _number(parent, key, path)
    if value < 0.0 or value > 1.0:
        raise RuntimeError(f"{path}.{key} must be in [0, 1]")
    return value


def _finite_vector(parent: dict, key: str, path: str, size: int) -> list[float]:
    value = parent.get(key)
    if not isinstance(value, list) or len(value) != size:
        raise RuntimeError(f"{path}.{key} must contain {size} numeric values")
    output = []
    for index, item in enumerate(value):
        if isinstance(item, bool) or not isinstance(item, (int, float)):
            raise RuntimeError(f"{path}.{key}[{index}] must be numeric")
        item = float(item)
        if not math.isfinite(item):
            raise RuntimeError(f"{path}.{key}[{index}] must be finite")
        output.append(item)
    return output


def _pose2d(parent: dict, key: str, path: str) -> tuple[float, float, float]:
    pose = _mapping(parent, key, path)
    if set(pose) != {"x", "y", "yaw"}:
        raise RuntimeError(f"{path}.{key} must contain exactly x/y/yaw")
    return (
        _number(pose, "x", f"{path}.{key}"),
        _number(pose, "y", f"{path}.{key}"),
        _number(pose, "yaw", f"{path}.{key}"),
    )


def _frame(value, path: str) -> str:
    if (
        not isinstance(value, str)
        or not value
        or value.startswith("/")
        or re.fullmatch(r"[A-Za-z][A-Za-z0-9_/]*", value) is None
    ):
        raise RuntimeError(f"{path} must be a relative ROS frame identifier")
    return value


def _topic(value, path: str) -> str:
    if (
        not isinstance(value, str)
        or re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", value) is None
    ):
        raise RuntimeError(f"{path} must be a non-root absolute ROS topic")
    return value


def _resolve_map_bundle(mission: dict, workspace_root: Path) -> Path:
    maps = _mapping(mission, "maps", "mission")
    manifest_path = _inside(
        workspace_root / str(maps.get("manifest", "")), workspace_root, "maps.manifest"
    )
    mission_state = _inside(
        workspace_root / str(maps.get("localization_state", "")),
        workspace_root,
        "maps.localization_state",
    )
    manifest = _load_yaml(manifest_path, "active map manifest")
    if not str(manifest.get("status", "")).startswith("active_"):
        raise RuntimeError("map manifest is not marked active")
    state = _mapping(manifest, "localization_state", "manifest")
    manifest_state = _inside(
        manifest_path.parent / str(state.get("file", "")),
        workspace_root,
        "manifest.localization_state.file",
    )
    if mission_state != manifest_state:
        raise RuntimeError("mission and active manifest select different pbstream files")
    expected_hash = state.get("sha256")
    if not isinstance(expected_hash, str) or re.fullmatch(r"[0-9a-f]{64}", expected_hash) is None:
        raise RuntimeError("manifest localization_state SHA-256 is invalid")
    if _digest(manifest_state) != expected_hash:
        raise RuntimeError("active pbstream SHA-256 mismatch")
    return manifest_state


def _resolve_runtime_contract(
    mission_filename: str, sensor_filename: str, vehicle_filename: str
) -> dict:
    """Resolve and cross-check runtime inputs from exactly three YAML files."""
    mission_path = Path(mission_filename).resolve(strict=True)
    if mission_path.name != "mission.yaml" or mission_path.parent.name != "config":
        raise RuntimeError("mission_config must select the V2 config/mission.yaml")
    workspace_root = mission_path.parent.parent.resolve(strict=True)
    mission_path = _inside(mission_path, workspace_root, "mission_config")
    sensor_path = _inside(Path(sensor_filename), workspace_root, "sensor_config")
    vehicle_path = _inside(Path(vehicle_filename), workspace_root, "vehicle_config")
    if sensor_path.name != "sensors.yaml" or sensor_path.parent != mission_path.parent:
        raise RuntimeError("sensor_config must select sibling config/sensors.yaml")
    if vehicle_path.name != "vehicle.yaml" or vehicle_path.parent != mission_path.parent:
        raise RuntimeError("vehicle_config must select sibling config/vehicle.yaml")

    mission = _load_yaml(mission_path, "mission_config")
    sensors = _load_yaml(sensor_path, "sensor_config")
    vehicle = _load_yaml(vehicle_path, "vehicle_config")
    map_frame = _frame(mission.get("frame_id"), "mission.frame_id")
    frames = _mapping(vehicle, "frames", "vehicle")
    published_frame = _frame(frames.get("base"), "vehicle.frames.base")
    c32 = _mapping(sensors, "c32", "sensors")
    h30 = _mapping(sensors, "h30_imu", "sensors")
    if c32.get("role") != "localization_mapping_global_and_local_planning":
        raise RuntimeError("C32 localization role changed")
    if h30.get("role") != "localization_and_motion_feedback":
        raise RuntimeError("H30 localization role changed")
    tracking_frame = _frame(h30.get("frame_id"), "sensors.h30_imu.frame_id")
    tracking_xyz = _finite_vector(h30, "base_xyz_m", "sensors.h30_imu", 3)
    tracking_rpy = _finite_vector(h30, "base_rpy_rad", "sensors.h30_imu", 3)
    if abs(tracking_rpy[0]) > 1.0e-9 or abs(tracking_rpy[1]) > 1.0e-9:
        raise RuntimeError("the admitted 2D initial-pose transform must remain planar")
    scan_frame = _frame(c32.get("scan_frame_id"), "sensors.c32.scan_frame_id")
    scan_topic = _topic(c32.get("scan_topic"), "sensors.c32.scan_topic")
    imu_topic = _topic(h30.get("conditioned_topic"), "sensors.h30_imu.conditioned_topic")

    localization = _mapping(mission, "localization", "mission")
    if localization.get("implementation") != "cartographer_ros_2d_frozen_map":
        raise RuntimeError("mission.localization implementation is not admitted")
    odom_frame = _frame(localization.get("odom_frame"), "mission.localization.odom_frame")
    tracked_pose_topic = _topic(
        localization.get("tracked_pose_topic"), "mission.localization.tracked_pose_topic"
    )
    quality_topic = _topic(
        localization.get("quality_topic"), "mission.localization.quality_topic"
    )
    diagnostics_topic = _topic(
        localization.get("diagnostics_topic"), "mission.localization.diagnostics_topic"
    )
    if len({scan_topic, imu_topic, tracked_pose_topic, quality_topic, diagnostics_topic}) != 5:
        raise RuntimeError("localization input/output topics must be unique")
    tracked_pose_timeout_s = _positive(
        localization, "tracked_pose_timeout_s", "mission.localization"
    )
    cart = _mapping(localization, "cartographer", "mission.localization")
    cart_path = "mission.localization.cartographer"
    booleans = {
        "provide_odom_frame": _boolean(cart, "provide_odom_frame", cart_path),
        "publish_frame_projected_to_2d": _boolean(
            cart, "publish_frame_projected_to_2d", cart_path
        ),
        "publish_tracked_pose": _boolean(cart, "publish_tracked_pose", cart_path),
        "use_pose_extrapolator": _boolean(cart, "use_pose_extrapolator", cart_path),
        "use_odometry": _boolean(cart, "use_odometry", cart_path),
        "use_imu_data": _boolean(cart, "use_imu_data", cart_path),
        "use_online_correlative_scan_matching": _boolean(
            cart, "use_online_correlative_scan_matching", cart_path
        ),
    }
    if (
        not booleans["provide_odom_frame"]
        or not booleans["publish_frame_projected_to_2d"]
        or not booleans["publish_tracked_pose"]
        or booleans["use_pose_extrapolator"]
        or booleans["use_odometry"]
        or not booleans["use_imu_data"]
        or not booleans["use_online_correlative_scan_matching"]
    ):
        raise RuntimeError("Cartographer source and 2D tracking policy changed")

    values = {
        "num_background_threads": _positive_integer(cart, "num_background_threads", cart_path),
        "rangefinder_sampling_ratio": _ratio(cart, "rangefinder_sampling_ratio", cart_path),
        "imu_sampling_ratio": _ratio(cart, "imu_sampling_ratio", cart_path),
    }
    for key in (
        "lookup_transform_timeout_s",
        "submap_publish_period_s",
        "pose_publish_period_s",
        "trajectory_publish_period_s",
        "min_range_m",
        "max_range_m",
        "missing_data_ray_length_m",
        "voxel_filter_size_m",
        "linear_search_window_m",
        "angular_search_window_rad",
        "motion_filter_max_time_s",
        "motion_filter_max_distance_m",
        "motion_filter_max_angle_rad",
        "submap_resolution_m",
    ):
        values[key] = _positive(cart, key, cart_path)
    values["min_z_m"] = _number(cart, "min_z_m", cart_path)
    values["max_z_m"] = _number(cart, "max_z_m", cart_path)
    for key in (
        "num_accumulated_range_data",
        "submap_num_range_data",
        "pure_localization_max_submaps",
        "optimize_every_n_nodes",
    ):
        values[key] = _positive_integer(cart, key, cart_path)
    values["constraint_sampling_ratio"] = _ratio(cart, "constraint_sampling_ratio", cart_path)
    values["global_sampling_ratio"] = _score(cart, "global_sampling_ratio", cart_path)
    if values["global_sampling_ratio"] != 0.0:
        raise RuntimeError("seeded fixed-map localization forbids unrestricted global search")
    values["global_constraint_search_after_s"] = _positive(
        cart, "global_constraint_search_after_s", cart_path)
    if values["global_constraint_search_after_s"] > ((1 << 63) - 1) / 1e9:
        raise RuntimeError("Cartographer connection interval exceeds steady-clock range")
    for key in ("constraint_min_score", "global_localization_min_score"):
        values[key] = _score(cart, key, cart_path)
    if values["min_range_m"] >= values["max_range_m"] or values["min_z_m"] >= values["max_z_m"]:
        raise RuntimeError("Cartographer range/Z bounds are inverted")

    projection = _mapping(c32, "pointcloud_to_scan", "sensors.c32")
    scan_min_range = _positive(projection, "range_min_m", "sensors.c32.pointcloud_to_scan")
    scan_max_range = _positive(projection, "range_max_m", "sensors.c32.pointcloud_to_scan")
    if values["min_range_m"] < scan_min_range or values["max_range_m"] > scan_max_range:
        raise RuntimeError("Cartographer range bounds exceed the produced C32 LaserScan")
    h30_xyz = h30.get("base_xyz_m")
    if not isinstance(h30_xyz, list) or len(h30_xyz) != 3:
        raise RuntimeError("sensors.h30_imu.base_xyz_m must contain three values")
    h30_height_m = float(h30_xyz[2])
    if not math.isfinite(h30_height_m):
        raise RuntimeError("sensors.h30_imu base height must be finite")
    scan_plane_in_tracking_m = -h30_height_m
    if not values["min_z_m"] <= scan_plane_in_tracking_m <= values["max_z_m"]:
        raise RuntimeError("Cartographer Z filter rejects the configured ground scan plane")

    stations = _mapping(mission, "stations", "mission")
    station_4 = _mapping(stations, "station_4", "mission.stations")
    station_4_pose = _pose2d(
        station_4, "navigation_pose", "mission.stations.station_4"
    )
    acceptance = _mapping(mission, "acceptance", "mission")
    parking = _mapping(acceptance, "station_4", "mission.acceptance")
    navigation = _mapping(mission, "navigation", "mission")
    nav2 = _mapping(navigation, "nav2", "mission.navigation")
    # Seed uncertainty is already bounded by the accepted final PARK and Nav2
    # tolerances. The upstream 7 m map-constraint search is not appropriate for
    # these known-start tasks: it can latch onto repeated warehouse structures.
    values["constraint_search_window_m"] = max(
        _positive(parking, "x_tolerance_m", "mission.acceptance.station_4"),
        _positive(parking, "y_tolerance_m", "mission.acceptance.station_4"),
    ) + _positive(nav2, "goal_xy_tolerance_m", "mission.navigation.nav2")
    values["constraint_search_window_rad"] = max(
        values["angular_search_window_rad"],
        _positive(parking, "yaw_tolerance_rad", "mission.acceptance.station_4"),
    )

    return {
        "workspace_root": workspace_root,
        "frozen_state": _resolve_map_bundle(mission, workspace_root),
        "map_frame": map_frame,
        "tracking_frame": tracking_frame,
        "base_to_tracking_xyz_m": tracking_xyz,
        "base_to_tracking_yaw_rad": tracking_rpy[2],
        "station_4_pose": station_4_pose,
        "published_frame": published_frame,
        "odom_frame": odom_frame,
        "scan_frame": scan_frame,
        "scan_topic": scan_topic,
        "imu_topic": imu_topic,
        "tracked_pose_topic": tracked_pose_topic,
        "quality_topic": quality_topic,
        "diagnostics_topic": diagnostics_topic,
        "tracked_pose_timeout_s": tracked_pose_timeout_s,
        **booleans,
        **values,
    }


def _finite_launch_value(value: str, label: str) -> float:
    try:
        output = float(value)
    except (TypeError, ValueError) as error:
        raise RuntimeError(f"{label} must be numeric") from error
    if not math.isfinite(output):
        raise RuntimeError(f"{label} must be finite")
    return output


def _resolve_initial_tracking_pose(context, contract: dict) -> dict:
    """Convert the confirmed map->base startup fact into map->tracking.

    Cartographer's StartTrajectory interface seeds the tracking frame, while
    operators reason about base_footprint.  The reviewed H30 extrinsic from
    sensors.yaml is therefore composed exactly once here.
    """
    source = LaunchConfiguration("initial_pose_source").perform(context).strip()
    explicit = [
        LaunchConfiguration(name).perform(context).strip()
        for name in ("initial_pose_x", "initial_pose_y", "initial_pose_yaw")
    ]
    if source == "station_4":
        if any(explicit):
            raise RuntimeError("station_4 initial pose cannot include explicit x/y/yaw")
        base_x, base_y, base_yaw = contract["station_4_pose"]
    elif source == "explicit":
        if not all(explicit):
            raise RuntimeError("explicit initial pose requires x, y and yaw together")
        base_x, base_y, base_yaw = (
            _finite_launch_value(explicit[0], "initial_pose_x"),
            _finite_launch_value(explicit[1], "initial_pose_y"),
            _finite_launch_value(explicit[2], "initial_pose_yaw"),
        )
    else:
        raise RuntimeError("initial_pose_source must be station_4 or explicit")

    tx, ty, _ = contract["base_to_tracking_xyz_m"]
    extrinsic_yaw = contract["base_to_tracking_yaw_rad"]
    cosine = math.cos(base_yaw)
    sine = math.sin(base_yaw)
    tracking_yaw = math.atan2(
        math.sin(base_yaw + extrinsic_yaw),
        math.cos(base_yaw + extrinsic_yaw),
    )
    return {
        "source": source,
        "base_x_m": base_x,
        "base_y_m": base_y,
        "base_yaw_rad": base_yaw,
        "tracking_x_m": base_x + cosine * tx - sine * ty,
        "tracking_y_m": base_y + sine * tx + cosine * ty,
        # The frozen 2D trajectory is ground-projected; map->tracking starts at z=0.
        "tracking_z_m": 0.0,
        "tracking_yaw_rad": tracking_yaw,
    }


def _lua(value) -> str:
    if isinstance(value, bool):
        return "true" if value else "false"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float) and math.isfinite(value):
        return format(value, ".17g")
    if isinstance(value, str) and re.fullmatch(r"[A-Za-z][A-Za-z0-9_/]*", value):
        return value
    raise RuntimeError("unsupported or unsafe Lua template value")


def _render_cartographer_configuration(template_text: str, contract: dict) -> str:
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
        "submap_num_range_data", "submap_resolution_m", "pure_localization_max_submaps",
        "optimize_every_n_nodes", "constraint_sampling_ratio", "global_sampling_ratio",
        "global_constraint_search_after_s", "constraint_search_window_m", "constraint_search_window_rad",
        "constraint_min_score", "global_localization_min_score",
    )
    values = {
        "MAP_FRAME": contract["map_frame"],
        "TRACKING_FRAME": contract["tracking_frame"],
        "PUBLISHED_FRAME": contract["published_frame"],
        "ODOM_FRAME": contract["odom_frame"],
    }
    values.update({name.upper(): contract[name] for name in names})
    tokens = set(_TOKEN_PATTERN.findall(template_text))
    expected = {f"@{key}@" for key in values}
    if tokens != expected:
        raise RuntimeError(
            f"Cartographer template token mismatch missing={sorted(expected - tokens)} "
            f"unknown={sorted(tokens - expected)}"
        )
    rendered = template_text
    for key, value in values.items():
        token = f"@{key}@"
        if rendered.count(token) != 1:
            raise RuntimeError(f"Cartographer template token {token} must occur exactly once")
        rendered = rendered.replace(token, _lua(value))
    if _TOKEN_PATTERN.search(rendered):
        raise RuntimeError("Cartographer template contains an unresolved token")
    return rendered


def _enabled(value: str) -> bool:
    normalized = value.strip().lower()
    if normalized in ("true", "1"):
        return True
    if normalized in ("false", "0"):
        return False
    raise RuntimeError("start_localization must be true/false")


def _launch_setup(context):
    if not _enabled(LaunchConfiguration("start_localization").perform(context)):
        return []
    autostart_quality = _enabled(
        LaunchConfiguration("autostart_quality").perform(context)
    )
    orchestrate_children = _enabled(
        LaunchConfiguration("orchestrate_children").perform(context)
    )
    if orchestrate_children and autostart_quality:
        raise RuntimeError(
            "orchestrate_children and autostart_quality cannot both be true"
        )
    # 正式定位运行时固定读取安装目录中的三份权威YAML。任意路径注入只保留在
    # `_resolve_runtime_contract` 纯逻辑接口中供离线测试，不能成为实车启动旁路。
    config_directory = (
        Path(get_package_share_directory("tjy_forklift_config")) / "config"
    )
    contract = _resolve_runtime_contract(
        str(config_directory / "mission.yaml"),
        str(config_directory / "sensors.yaml"),
        str(config_directory / "vehicle.yaml"),
    )
    initial_pose = _resolve_initial_tracking_pose(context, contract)
    package_share = Path(get_package_share_directory("tjy_forklift_localization"))
    template_path = package_share / "config" / "forklift_2d_frozen_localization.lua.in"
    rendered = _render_cartographer_configuration(
        template_path.read_text(encoding="utf-8"), contract
    )
    generated_directory = Path(tempfile.mkdtemp(prefix="tjy_forklift_cartographer_"))
    generated_name = "forklift_2d_frozen_localization.lua"
    (generated_directory / generated_name).write_text(rendered, encoding="utf-8")

    cartographer = Node(
        package="cartographer_ros",
        executable="cartographer_node",
        name="forklift_cartographer_localization",
        output="screen",
        parameters=[{"use_sim_time": LaunchConfiguration("use_sim_time")}],
        arguments=[
            "-configuration_directory", str(generated_directory),
            "-configuration_basename", generated_name,
            "-load_state_filename", str(contract["frozen_state"]),
            "-load_frozen_state=true",
            # Standard Cartographer metrics prove a live-to-frozen constraint;
            # local SLAM timestamps alone cannot prove map localization.
            "-collect_metrics=true",
            "-start_trajectory_with_default_topics=false",
        ],
        remappings=[
            ("scan", contract["scan_topic"]),
            ("imu", contract["imu_topic"]),
            ("tracked_pose", contract["tracked_pose_topic"]),
        ],
    )
    quality = LifecycleNode(
        namespace="",
        package="tjy_forklift_localization",
        executable="forklift_localization_quality_node",
        name="forklift_localization_quality",
        output="screen",
        additional_env={"FASTRTPS_DEFAULT_PROFILES_FILE": str(
            config_directory / "control_udp_transport.xml")},
        parameters=[{
            "tracked_pose_topic": contract["tracked_pose_topic"],
            "diagnostics_topic": contract["diagnostics_topic"],
            "quality_topic": contract["quality_topic"],
            "expected_map_frame": contract["map_frame"],
            "maximum_tracked_pose_age_s": contract["tracked_pose_timeout_s"],
        }],
    )
    runtime = LifecycleNode(
        namespace="",
        package="tjy_forklift_localization",
        executable="forklift_localization_runtime_node",
        name="forklift_localization_runtime",
        output="screen",
        additional_env={"FASTRTPS_DEFAULT_PROFILES_FILE": str(
            config_directory / "control_udp_transport.xml")},
        parameters=[{
            "tracked_pose_topic": contract["tracked_pose_topic"],
            "quality_topic": contract["quality_topic"],
            "diagnostics_topic": contract["diagnostics_topic"],
            "map_frame": contract["map_frame"],
            "odom_frame": contract["odom_frame"],
            "base_frame": contract["published_frame"],
            "cartographer_node_fqn": "/forklift_cartographer_localization",
            "quality_node_fqn": "/forklift_localization_quality",
            "maximum_age_s": contract["tracked_pose_timeout_s"],
            "trajectory_configuration_directory": str(generated_directory),
            "trajectory_configuration_basename": generated_name,
            "trajectory_start_service": "/start_trajectory",
            "trajectory_initial_x_m": initial_pose["tracking_x_m"],
            "trajectory_initial_y_m": initial_pose["tracking_y_m"],
            "trajectory_initial_z_m": initial_pose["tracking_z_m"],
            "trajectory_initial_yaw_rad": initial_pose["tracking_yaw_rad"],
            "trajectory_relative_to_id": 0,
        }],
    )
    lifecycle_events = []
    children = [cartographer]
    if orchestrate_children:
        # The shared production manager configures/activates quality directly.
        # Its server must exist before that manager's configure-all pass.
        # Cartographer still starts only after the aggregate becomes ACTIVE.
        lifecycle_events = [
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=runtime,
                goal_state="active",
                entities=children,
            )),
        ]
        children = []
    if autostart_quality:
        lifecycle_events += [
            RegisterEventHandler(OnProcessStart(
                target_action=quality,
                on_start=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=lambda action: action == quality,
                    transition_id=Transition.TRANSITION_CONFIGURE,
                ))],
            )),
            RegisterEventHandler(OnStateTransition(
                target_lifecycle_node=quality,
                goal_state="inactive",
                entities=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=lambda action: action == quality,
                    transition_id=Transition.TRANSITION_ACTIVATE,
                ))],
            )),
        ]

    def _cleanup(_context):
        shutil.rmtree(generated_directory, ignore_errors=True)
        return []

    cleanup = RegisterEventHandler(OnShutdown(
        on_shutdown=[OpaqueFunction(function=_cleanup)]
    ))
    return [*lifecycle_events, runtime, quality, *children, cleanup]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "start_localization", default_value="false",
            description="Fail-closed enable; false constructs no ROS node.",
        ),
        DeclareLaunchArgument(
            "autostart_quality", default_value="false",
            description=(
                "Observation-only opt-in; production lifecycle ordering keeps this false."
            ),
        ),
        DeclareLaunchArgument(
            "orchestrate_children", default_value="false",
            description=(
                "Start Cartographer after the aggregate is ACTIVE; the shared "
                "lifecycle manager owns runtime and quality transitions."
            ),
        ),
        DeclareLaunchArgument(
            "initial_pose_source",
            description=(
                "Required startup fact: station_4 uses its mission.yaml pose; "
                "explicit requires x/y/yaw."
            ),
        ),
        DeclareLaunchArgument("initial_pose_x", default_value=""),
        DeclareLaunchArgument("initial_pose_y", default_value=""),
        DeclareLaunchArgument("initial_pose_yaw", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        OpaqueFunction(function=_launch_setup),
    ])
