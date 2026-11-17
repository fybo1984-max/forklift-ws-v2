"""Locked upstream Nav2 graph for forklift transport navigation.

The default launch path creates no node.  Even when explicitly enabled, the
graph owns no CAN interface and publishes only the final smoothed Twist topic
consumed by the separately gated V2 intent boundary.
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
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.parameter_descriptions import ParameterValue



class _NoAliasDumper(yaml.SafeDumper):
    """YAML 转储器：禁止锚点/别名。

    ROS2 参数解析器不支持 YAML 别名，而 costmap 各层常引用同一份 dict/list，
    safe_dump 默认会输出 "*id001"，导致所有 nav2 节点在初始化 rcl 时崩溃。
    """

    def ignore_aliases(self, data):  # noqa: D102 - PyYAML 接口
        return True

_TOKEN_PATTERN = re.compile(r"@[A-Z0-9_]+@")
_REQUIRED_PACKAGES = (
    "nav2_map_server",
    "nav2_planner",
    "nav2_controller",
    "nav2_costmap_2d",
    "nav2_behaviors",
    "nav2_behavior_tree",
    "nav2_bt_navigator",
    "nav2_lifecycle_manager",
    "nav2_smac_planner",
    "nav2_regulated_pure_pursuit_controller",
    "nav2_velocity_smoother",
)
_BT_PLUGIN_LIBRARIES = (
    "nav2_compute_path_to_pose_action_bt_node",
    "nav2_follow_path_action_bt_node",
    "nav2_wait_action_bt_node",
    "nav2_clear_costmap_service_bt_node",
    "nav2_rate_controller_bt_node",
    "nav2_pipeline_sequence_bt_node",
    "nav2_goal_reached_condition_bt_node",
    "nav2_globally_updated_goal_condition_bt_node",
    "nav2_is_path_valid_condition_bt_node",
)


def _load_yaml(path: Path, label: str) -> dict:
    with path.open("r", encoding="utf-8") as stream:
        value = yaml.safe_load(stream)
    if not isinstance(value, dict) or value.get("schema_version") != 1:
        raise RuntimeError(f"{label} has an unsupported schema")
    return value


def _inside(path: Path, root: Path, label: str) -> Path:
    resolved = path.resolve(strict=True)
    try:
        resolved.relative_to(root)
    except ValueError as error:
        raise RuntimeError(f"{label} must remain inside the V2 deployment") from error
    if not resolved.is_file():
        raise RuntimeError(f"{label} must be a regular file")
    return resolved


def _mapping(parent: dict, key: str, path: str) -> dict:
    value = parent.get(key)
    if not isinstance(value, dict):
        raise RuntimeError(f"{path}.{key} must be a mapping")
    return value


def _number(parent: dict, key: str, path: str, *, positive=True) -> float:
    value = parent.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RuntimeError(f"{path}.{key} must be numeric")
    result = float(value)
    if not math.isfinite(result) or (positive and result <= 0.0):
        raise RuntimeError(f"{path}.{key} has an invalid value")
    return result


def _integer(parent: dict, key: str, path: str) -> int:
    value = parent.get(key)
    if isinstance(value, bool) or not isinstance(value, int) or value <= 0:
        raise RuntimeError(f"{path}.{key} must be a positive integer")
    return value


def _topic(value, path: str) -> str:
    if not isinstance(value, str) or re.fullmatch(
        r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", value
    ) is None:
        raise RuntimeError(f"{path} must be a non-root absolute ROS topic")
    return value


def _frame(value, path: str) -> str:
    if not isinstance(value, str) or re.fullmatch(
        r"[A-Za-z][A-Za-z0-9_/]*", value
    ) is None:
        raise RuntimeError(f"{path} must be a relative ROS frame")
    return value


def _runtime_output_file(value, root: Path, label: str) -> Path:
    if not isinstance(value, str):
        raise RuntimeError(f"{label} must be a string")
    path = Path(value)
    if not path.is_absolute() or path.name == "" or ".." in path.parts:
        raise RuntimeError(f"{label} must be a normalized absolute file path")
    runtime_root = (root / "runtime").resolve(strict=True)
    resolved = path.resolve(strict=False)
    try:
        resolved.relative_to(runtime_root)
    except ValueError as error:
        raise RuntimeError(f"{label} must stay inside the V2 runtime directory") from error
    return resolved


def _digest(path: Path) -> str:
    result = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def _manifest_file(section: dict, manifest_path: Path, root: Path, label: str) -> Path:
    path = _inside(manifest_path.parent / str(section.get("file", "")), root, label)
    expected = section.get("sha256")
    if not isinstance(expected, str) or re.fullmatch(r"[0-9a-f]{64}", expected) is None:
        raise RuntimeError(f"{label} SHA-256 is invalid")
    if _digest(path) != expected:
        raise RuntimeError(f"{label} SHA-256 mismatch")
    return path


def _resolve_map_bundle(mission: dict, root: Path) -> tuple[Path, float]:
    maps = _mapping(mission, "maps", "mission")
    manifest_path = _inside(root / str(maps.get("manifest", "")), root, "maps.manifest")
    manifest = _load_yaml(manifest_path, "active map manifest")
    if not str(manifest.get("status", "")).startswith("active_"):
        raise RuntimeError("map manifest is not active")
    nav_section = _mapping(manifest, "navigation_yaml", "manifest")
    image_section = _mapping(manifest, "navigation_image", "manifest")
    nav_yaml = _manifest_file(nav_section, manifest_path, root, "navigation map YAML")
    nav_image = _manifest_file(image_section, manifest_path, root, "navigation map image")
    selected = _inside(
        root / str(maps.get("navigation_yaml", "")), root, "maps.navigation_yaml"
    )
    if selected != nav_yaml:
        raise RuntimeError("mission and active manifest select different navigation maps")
    resolution = _number(image_section, "resolution_m", "manifest.navigation_image")
    with nav_yaml.open("r", encoding="utf-8") as stream:
        map_metadata = yaml.safe_load(stream)
    if not isinstance(map_metadata, dict):
        raise RuntimeError("navigation map YAML is not a mapping")
    if map_metadata.get("image") != nav_image.name:
        raise RuntimeError("navigation map YAML and manifest select different images")
    yaml_resolution = map_metadata.get("resolution")
    if isinstance(yaml_resolution, bool) or not isinstance(yaml_resolution, (int, float)):
        raise RuntimeError("navigation map YAML resolution is invalid")
    if not math.isclose(float(yaml_resolution), resolution, rel_tol=0.0, abs_tol=1.0e-12):
        raise RuntimeError("navigation map YAML and manifest resolution disagree")
    return nav_yaml, resolution


def _footprint(points, path: str) -> list[list[float]]:
    if not isinstance(points, list) or len(points) < 3:
        raise RuntimeError(f"{path} must contain at least three points")
    output = []
    for index, point in enumerate(points):
        if not isinstance(point, list) or len(point) != 2:
            raise RuntimeError(f"{path}[{index}] must be [x, y]")
        xy = [float(point[0]), float(point[1])]
        if not all(math.isfinite(value) for value in xy):
            raise RuntimeError(f"{path}[{index}] must be finite")
        output.append(xy)
    return output


def _resolve_runtime_contract(
    mission_filename: str, sensor_filename: str, vehicle_filename: str
) -> dict:
    mission_path = Path(mission_filename).resolve(strict=True)
    if mission_path.name != "mission.yaml" or mission_path.parent.name != "config":
        raise RuntimeError("mission_config must select the V2 config/mission.yaml")
    root = mission_path.parent.parent.resolve(strict=True)
    mission_path = _inside(mission_path, root, "mission_config")
    sensor_path = _inside(Path(sensor_filename), root, "sensor_config")
    vehicle_path = _inside(Path(vehicle_filename), root, "vehicle_config")
    if sensor_path.name != "sensors.yaml" or sensor_path.parent != mission_path.parent:
        raise RuntimeError("sensor_config must select sibling config/sensors.yaml")
    if vehicle_path.name != "vehicle.yaml" or vehicle_path.parent != mission_path.parent:
        raise RuntimeError("vehicle_config must select sibling config/vehicle.yaml")

    mission = _load_yaml(mission_path, "mission_config")
    sensors = _load_yaml(sensor_path, "sensor_config")
    vehicle = _load_yaml(vehicle_path, "vehicle_config")
    navigation = _mapping(mission, "navigation", "mission")
    runtime = _mapping(navigation, "runtime", "mission.navigation")
    nav2 = _mapping(navigation, "nav2", "mission.navigation")
    progress = _mapping(navigation, "progress_checker", "mission.navigation")
    keepout = _mapping(navigation, "keepout", "mission.navigation")
    motion = _mapping(vehicle, "motion", "vehicle")
    geometry = _mapping(vehicle, "geometry", "vehicle")
    frames = _mapping(vehicle, "frames", "vehicle")
    c32 = _mapping(sensors, "c32", "sensors")
    olei = _mapping(sensors, "olei_near_field", "sensors")
    owner_ros = _mapping(_mapping(vehicle, "can", "vehicle"), "owner_ros", "vehicle.can")

    if navigation.get("implementation") != "nav2_humble_smac_hybrid_rpp":
        raise RuntimeError("navigation implementation is not admitted")
    if navigation.get("planner_plugin") != "nav2_smac_planner/SmacPlannerHybrid":
        raise RuntimeError("only upstream SmacPlannerHybrid is admitted")
    if navigation.get("controller_plugin") != (
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    ):
        raise RuntimeError("only upstream RegulatedPurePursuitController is admitted")
    if navigation.get("motion_model") != "REEDS_SHEPP":
        raise RuntimeError("station-to-station navigation must use reviewed REEDS_SHEPP")
    if navigation.get("recovery_behaviors") != ["wait"]:
        raise RuntimeError("only the Wait recovery behavior is admitted")
    if navigation.get("near_field_costmap_sources") != []:
        raise RuntimeError("OLEI sources must remain outside Nav2 costmaps")
    keepout_enabled = keepout.get("enabled")
    if not isinstance(keepout_enabled, bool):
        raise RuntimeError("navigation.keepout.enabled must be boolean")
    if keepout.get("dds_transport") != "udp":
        raise RuntimeError("navigation.keepout.dds_transport must be udp")
    map_topic = _topic(
        navigation.get("map_topic"), "mission.navigation.map_topic"
    )
    keepout_topics = {
        "map_topic": map_topic,
        "keepout_state_topic": _topic(keepout.get("state_topic"), "navigation.keepout.state_topic"),
        "keepout_mask_topic": _topic(keepout.get("mask_topic"), "navigation.keepout.mask_topic"),
        "keepout_filter_info_topic": _topic(
            keepout.get("filter_info_topic"), "navigation.keepout.filter_info_topic"
        ),
        "keepout_status_topic": _topic(keepout.get("status_topic"), "navigation.keepout.status_topic"),
        "keepout_global_costmap_topic": _topic(
            keepout.get("global_costmap_topic"),
            "navigation.keepout.global_costmap_topic",
        ),
    }
    if len(set(keepout_topics.values())) != 6:
        raise RuntimeError("keepout topics must be distinct")
    station_1_polygon = keepout.get("station_1_polygon")
    station_2_polygon = keepout.get("station_2_polygon")
    station_3_polygon = keepout.get("station_3_polygon")
    if keepout_enabled:
        _footprint(station_1_polygon, "navigation.keepout.station_1_polygon")
        _footprint(station_2_polygon, "navigation.keepout.station_2_polygon")
        _footprint(station_3_polygon, "navigation.keepout.station_3_polygon")
    elif station_1_polygon is not None or station_2_polygon is not None or station_3_polygon is not None:
        raise RuntimeError("disabled keepout polygons must remain null")
    if _topic(
        navigation.get("navigate_to_pose_action"),
        "mission.navigation.navigate_to_pose_action",
    ) != "/navigate_to_pose":
        raise RuntimeError("the locked root Nav2 action name changed")
    if c32.get("role") != "localization_mapping_global_and_local_planning":
        raise RuntimeError("C32 planning role changed")
    if olei.get("localization_source") is not False or olei.get("global_planning_source") is not False:
        raise RuntimeError("OLEI planning/localization role changed")

    scan_topic = _topic(c32.get("scan_topic"), "sensors.c32.scan_topic")
    if _topic(navigation.get("costmap_observation_topic"), "navigation.costmap_observation_topic") != scan_topic:
        raise RuntimeError("both Nav2 costmaps must observe only the C32 scan")
    olei_topics = {
        _topic(sensor.get("topic"), f"olei.sensors[{index}].topic")
        for index, sensor in enumerate(olei.get("sensors", []))
    }
    if scan_topic in olei_topics:
        raise RuntimeError("C32 scan topic conflicts with an OLEI topic")

    topics = {
        "raw_cmd_vel_topic": _topic(
            runtime.get("controller_cmd_vel_topic"),
            "mission.navigation.runtime.controller_cmd_vel_topic",
        ),
        "cmd_vel_topic": _topic(runtime.get("cmd_vel_topic"), "navigation.runtime.cmd_vel_topic"),
        "odom_topic": _topic(runtime.get("odometry_topic"), "navigation.runtime.odometry_topic"),
        "safety_gate_topic": _topic(owner_ros.get("safety_gate_topic"), "vehicle.can.owner_ros.safety_gate_topic"),
    }
    if len(set(topics.values())) != len(topics):
        raise RuntimeError("Nav2 runtime topics must be distinct")

    values = {}
    for key in (
        "controller_frequency_hz", "replan_frequency_hz", "wait_retry_duration_s",
        "transform_tolerance_s", "goal_xy_tolerance_m", "parking_handoff_xy_tolerance_m", "goal_yaw_tolerance_rad",
        "local_costmap_size_m", "local_costmap_update_frequency_hz",
        "local_costmap_publish_frequency_hz", "global_costmap_update_frequency_hz",
        "global_costmap_publish_frequency_hz", "inflation_radius_m",
        "inflation_cost_scaling_factor", "obstacle_max_range_m", "raytrace_max_range_m",
        "planner_max_time_s", "analytic_expansion_ratio",
        "analytic_expansion_max_length_m", "reverse_penalty", "change_penalty",
        "non_straight_penalty", "obstacle_cost_penalty", "lookup_table_size_m",
        "lookahead_distance_m", "min_lookahead_distance_m", "max_lookahead_distance_m",
        "lookahead_time_s", "approach_velocity_scaling_distance_m",
        "collision_time_horizon_s", "cost_scaling_distance_m", "cost_scaling_gain",
        "max_angular_acceleration_radps2", "smoother_max_acceleration_mps2",
    ):
        values[key] = _number(nav2, key, "mission.navigation.nav2")
    values["retrospective_penalty"] = _number(
        nav2, "retrospective_penalty", "mission.navigation.nav2", positive=False
    )
    if not 0.0 <= values["retrospective_penalty"] < 1.0:
        raise RuntimeError("Smac retrospective penalty must be in [0, 1)")
    values["smoother_max_deceleration_mps2"] = _number(
        nav2, "smoother_max_deceleration_mps2", "mission.navigation.nav2", positive=False
    )
    if values["smoother_max_deceleration_mps2"] >= 0.0:
        raise RuntimeError("smoother deceleration must be negative")
    for key in (
        "bt_loop_duration_ms", "default_server_timeout_ms", "wait_for_service_timeout_ms",
        "planner_max_iterations", "planner_max_on_approach_iterations", "angle_quantization_bins",
        "planner_downsampling_factor",
    ):
        values[key] = _integer(nav2, key, "mission.navigation.nav2")
    if values["planner_downsampling_factor"] not in (1, 2):
        raise RuntimeError("reviewed Smac search profiles are 1 and 2")
    wait_seconds = values["wait_retry_duration_s"]
    if not wait_seconds.is_integer():
        raise RuntimeError("Humble Wait BT duration must be whole seconds")
    if not values["local_costmap_size_m"].is_integer():
        raise RuntimeError(
            "Humble local costmap width/height must be whole metres; "
            "refusing a silent rounded geometry change"
        )
    if (
        values["replan_frequency_hz"] > values["controller_frequency_hz"]
        or values["local_costmap_publish_frequency_hz"]
        > values["local_costmap_update_frequency_hz"]
        or values["global_costmap_publish_frequency_hz"]
        > values["global_costmap_update_frequency_hz"]
        or values["raytrace_max_range_m"] < values["obstacle_max_range_m"]
        or values["goal_yaw_tolerance_rad"] > math.pi
        or values["parking_handoff_xy_tolerance_m"] < values["goal_xy_tolerance_m"]
        or values["parking_handoff_xy_tolerance_m"] > 0.30
        or values["reverse_penalty"] < 1.0
        or values["non_straight_penalty"] < 1.0
        or values["min_lookahead_distance_m"] > values["lookahead_distance_m"]
        or values["lookahead_distance_m"] > values["max_lookahead_distance_m"]
        or values["planner_max_on_approach_iterations"] > values["planner_max_iterations"]
        or values["angle_quantization_bins"] < 8
        or values["angle_quantization_bins"] % 2 != 0
    ):
        raise RuntimeError("mission.navigation.nav2 contains contradictory values")

    map_yaml, map_resolution = _resolve_map_bundle(mission, root)
    # Smac returns cell-centred endpoints. A coarse endpoint outside the real
    # goal tolerance can cause endless re-planning even when following succeeds.
    origin = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))["origin"]
    search_resolution = map_resolution * values["planner_downsampling_factor"]
    for station, settings in _mapping(mission, "stations", "mission").items():
        pose = settings.get("pivot_axis_pose", settings.get("pre_dock_pose"))
        if pose is None:
            continue
        error = math.hypot(*[
            origin[i] + (math.floor((pose[axis] - origin[i]) / search_resolution) + 0.5)
            * search_resolution - pose[axis] for i, axis in enumerate(("x", "y"))
        ])
        if error > values["goal_xy_tolerance_m"]:
            raise RuntimeError(
                f"{station}: Smac endpoint quantization {error:.4f}m exceeds "
                "goal_xy_tolerance_m; use the original map resolution")
    # Plan against the speed the sole owner can encode, not an unreachable
    # cruise request hidden behind a lower traction-demand cap.
    wheel_speed = min(
        _number(motion, "max_steered_wheel_speed_mps", "vehicle.motion"),
        _integer(motion, "max_traction_demand", "vehicle.motion") *
        _number(motion, "traction_feedback_speed_per_rpm_mps", "vehicle.motion"),
    )
    cruise_speed = min(_number(motion, "cruise_speed_mps", "vehicle.motion"), wheel_speed)
    precision_speed = _number(motion, "precision_speed_min_mps", "vehicle.motion")
    # RPP scales v linearly with remaining distance: its peak requested
    # deceleration is v² / distance, not v² / (2 * distance). Allow one
    # controller period too, so raising vehicle speed cannot silently retain
    # a slowdown distance that the existing smoother cannot follow.
    values["approach_velocity_scaling_distance_m"] = max(
        values["approach_velocity_scaling_distance_m"],
        cruise_speed * cruise_speed / abs(values["smoother_max_deceleration_mps2"])
        + cruise_speed / values["controller_frequency_hz"],
    )
    turning_radius = _number(
        motion, "normal_minimum_turning_radius_m", "vehicle.motion"
    )
    scan_projection = _mapping(c32, "pointcloud_to_scan", "sensors.c32")
    imu_xyz = _mapping(sensors, "h30_imu", "sensors").get("base_xyz_m")
    if (not isinstance(imu_xyz, list) or len(imu_xyz) != 3
            or isinstance(imu_xyz[2], bool) or not isinstance(imu_xyz[2], (int, float))
            or not math.isfinite(imu_xyz[2]) or imu_xyz[2] < 0.0):
        raise RuntimeError("sensors.h30_imu.base_xyz_m must define a finite nonnegative height")
    scan_min_range = _number(scan_projection, "range_min_m", "sensors.c32.pointcloud_to_scan")
    scan_max_range = _number(scan_projection, "range_max_m", "sensors.c32.pointcloud_to_scan")
    if values["obstacle_max_range_m"] > scan_max_range or values["raytrace_max_range_m"] > scan_max_range:
        raise RuntimeError("Nav2 obstacle ranges exceed the produced C32 scan")
    if values["analytic_expansion_max_length_m"] < 4.0 * turning_radius:
        raise RuntimeError("Smac analytic expansion length is below four turning radii")

    cmd_vel_timeout = _number(runtime, "cmd_vel_timeout_s", "navigation.runtime")
    if 1.0 / values["controller_frequency_hz"] >= cmd_vel_timeout:
        raise RuntimeError("controller cadence cannot satisfy the Twist freshness lease")
    physical_empty = _footprint(geometry.get("empty_footprint"), "vehicle.geometry.empty_footprint")
    physical_loaded = _footprint(
        geometry.get("loaded_standard_pallet_footprint"), "vehicle.geometry.loaded_standard_pallet_footprint")
    longitudinal_clearance = _number(olei, "resume_distance_m", "sensors.olei_near_field")
    lateral_clearance = _number(olei, "lateral_resume_distance_m", "sensors.olei_near_field")
    if (longitudinal_clearance <= _number(olei, "stop_distance_m", "sensors.olei_near_field")
            or lateral_clearance <= _number(olei, "lateral_stop_distance_m", "sensors.olei_near_field")):
        raise RuntimeError("navigation requires the Safety hold/resume hysteresis")
    empty_planning = _planning_footprint(physical_empty, longitudinal_clearance, lateral_clearance)
    loaded_planning = _planning_footprint(physical_loaded, longitudinal_clearance, lateral_clearance)
    padding = _number(geometry, "costmap_padding_m", "vehicle.geometry")
    largest_inscribed = max(min(abs(c) for p in shape for c in p) + padding
                            for shape in (empty_planning, loaded_planning))
    largest_circumscribed = max(math.hypot(abs(p[0]) + padding, abs(p[1]) + padding)
                               for shape in (empty_planning, loaded_planning) for p in shape)

    return {
        "workspace_root": root,
        "empty_footprint": physical_empty,
        "empty_planning_footprint": empty_planning,
        "loaded_planning_footprint": loaded_planning,
        "cost_regulation_enabled": (values["inflation_radius_m"] >= largest_circumscribed
            and largest_inscribed < values["cost_scaling_distance_m"] <= values["inflation_radius_m"]),
        "planning_inscribed_radius_m": largest_inscribed,
        "planning_circumscribed_radius_m": largest_circumscribed,
        "map_yaml": map_yaml,
        "map_resolution_m": map_resolution,
        # Smac 1.1.20 has no parent to backtrace once both poses occupy the
        # same XY/heading node. The outside-waypoint handoff must contain that
        # cell, including its farthest corner. Pivot/precision owns subsequent
        # alignment; controller and contact tolerances keep their own units.
        "navigation_handoff_xy_tolerance_m": max(
            values["goal_xy_tolerance_m"], math.sqrt(2.0) * search_resolution),
        "map_frame": _frame(mission.get("frame_id"), "mission.frame_id"),
        "map_topic": map_topic,
        "odom_frame": _frame(_mapping(mission, "localization", "mission").get("odom_frame"), "mission.localization.odom_frame"),
        "docking_alignment_bt_path": _runtime_output_file(
            runtime.get("docking_alignment_behavior_tree_path"), root,
            "mission.navigation.runtime.docking_alignment_behavior_tree_path",
        ),
        "parking_handoff_bt_path": _runtime_output_file(
            runtime.get("parking_handoff_behavior_tree_path"), root,
            "mission.navigation.runtime.parking_handoff_behavior_tree_path",
        ),
        # Nav2 reaches the outside waypoint; the following precision controller
        # owns the separate millimetre-scale axis closure.
        "docking_alignment_xy_tolerance_m": values["goal_xy_tolerance_m"],
        "base_frame": _frame(frames.get("base"), "vehicle.frames.base"),
        "scan_topic": scan_topic,
        # Frozen 2D localization places the H30 tracking plane at map z=0.
        # Consequently base/ground_scan may be at -H30 height. The C32 projection
        # already filters real vehicle-ground heights before flattening points.
        "projected_scan_min_height_m": -float(imu_xyz[2]),
        "olei_topics": olei_topics,
        "loaded_footprint": _footprint(
            geometry.get("loaded_standard_pallet_footprint"),
            "vehicle.geometry.loaded_standard_pallet_footprint",
        ),
        "costmap_padding_m": _number(geometry, "costmap_padding_m", "vehicle.geometry"),
        "cruise_speed_mps": cruise_speed,
        "precision_speed_min_mps": precision_speed,
        "turning_radius_m": turning_radius,
        "motion_model": navigation.get("motion_model"),
        "maximum_yaw_rate_radps": cruise_speed / turning_radius,
        "scan_min_range_m": scan_min_range,
        "cmd_vel_timeout_s": cmd_vel_timeout,
        "nav2_status_timeout_s": _number(navigation, "nav2_status_timeout_s", "navigation"),
        "progress_radius_m": _number(progress, "required_movement_radius_m", "navigation.progress_checker"),
        "progress_allowance_s": _number(progress, "movement_time_allowance_s", "navigation.progress_checker"),
        "safety_gate_timeout_s": _number(_mapping(vehicle, "can", "vehicle"), "safety_gate_timeout_s", "vehicle.can"),
        "keepout_enabled": keepout_enabled,
        "keepout_state_timeout_s": _number(
            keepout, "state_timeout_s", "navigation.keepout"
        ),
        "keepout_global_costmap_timeout_s": _number(
            keepout, "global_costmap_timeout_s", "navigation.keepout"
        ),
        **keepout_topics,
        **topics,
        **values,
    }


def _format_scalar(value: float) -> str:
    return format(value, ".17g")


def _render_behavior_tree(template_text: str, contract: dict) -> str:
    values = {
        "REPLAN_FREQUENCY_HZ": _format_scalar(contract["replan_frequency_hz"]),
        "WAIT_RETRY_DURATION_S": str(int(contract["wait_retry_duration_s"])),
        "MAP_FRAME": contract["map_frame"],
        "BASE_FRAME": contract["base_frame"],
    }
    tokens = set(_TOKEN_PATTERN.findall(template_text))
    expected = {f"@{key}@" for key in values}
    if tokens != expected:
        raise RuntimeError(
            f"BT template token mismatch missing={sorted(expected - tokens)} "
            f"unknown={sorted(tokens - expected)}"
        )
    rendered = template_text
    for token in tokens:
        if rendered.count(token) != 1:
            raise RuntimeError(f"BT template token {token} must occur exactly once")
        rendered = rendered.replace(token, values[token[1:-1]])
    return rendered


def _render_rejected_through_poses_tree() -> str:
    """返回确定性失败且不含任何运动节点的 ThroughPoses 树。"""
    return """<?xml version=\"1.0\"?>
<root main_tree_to_execute=\"MainTree\">
  <BehaviorTree ID=\"MainTree\">
    <AlwaysFailure/>
  </BehaviorTree>
</root>
"""


def _render_parking_handoff_tree(template_text: str, contract: dict) -> str:
    """Reuse the ordinary native tree with the bounded parking goal checker."""
    rendered = _render_behavior_tree(template_text, contract)
    checker = 'goal_checker_id="goal_checker"'
    if rendered.count(checker) != 1:
        raise RuntimeError("parking handoff requires one ordinary FollowPath checker")
    return rendered.replace(checker, 'goal_checker_id="parking_handoff_goal_checker"')


def _planning_footprint(points, longitudinal_clearance_m, lateral_clearance_m):
    """Body-frame bounds plus Safety resume space; Nav2 adds padding separately."""
    if longitudinal_clearance_m <= 0.0 or lateral_clearance_m <= 0.0:
        raise RuntimeError("navigation clearance must be positive")
    x_min = min(p[0] for p in points) - longitudinal_clearance_m
    x_max = max(p[0] for p in points) + longitudinal_clearance_m
    y_min = min(p[1] for p in points) - lateral_clearance_m
    y_max = max(p[1] for p in points) + lateral_clearance_m
    return [[x_min, y_min], [x_min, y_max], [x_max, y_max], [x_max, y_min]]


def _footprint_parameter(points: list[list[float]]) -> str:
    return "[" + ", ".join(f"[{_format_scalar(x)}, {_format_scalar(y)}]" for x, y in points) + "]"


def _render_nav2_parameters(contract: dict, bt_xml: Path, autostart: bool) -> dict:
    through_poses_bt_xml = bt_xml.with_name("navigate_through_poses_rejected.xml")
    # Start conservatively loaded; the existing navigation adapter projects
    # the sole Mission load state onto Nav2's standard footprint inputs.
    footprint = _footprint_parameter(contract["loaded_planning_footprint"])
    observation = {
        "topic": contract["scan_topic"],
        "data_type": "LaserScan",
        "clearing": True,
        "marking": True,
        "min_obstacle_height": contract["projected_scan_min_height_m"],
        # C32 emits infinity for no return. These rays must clear an obstacle
        # after removal even when no background surface produces a finite hit.
        "inf_is_valid": True,
        "obstacle_min_range": contract["scan_min_range_m"],
        "obstacle_max_range": contract["obstacle_max_range_m"],
        "raytrace_min_range": contract["scan_min_range_m"],
        "raytrace_max_range": contract["raytrace_max_range_m"],
    }
    inflation = {
        "plugin": "nav2_costmap_2d::InflationLayer",
        "inflation_radius": contract["inflation_radius_m"],
        "cost_scaling_factor": contract["inflation_cost_scaling_factor"],
    }
    static_layer = {
        "plugin": "nav2_costmap_2d::StaticLayer",
        "map_subscribe_transient_local": True,
        "map_topic": contract["map_topic"],
    }
    common_costmap = {
        "robot_base_frame": contract["base_frame"],
        "footprint": footprint,
        "footprint_padding": contract["costmap_padding_m"],
        "resolution": contract["map_resolution_m"],
        "transform_tolerance": contract["transform_tolerance_s"],
        "always_send_full_costmap": True,
    }
    # Smac Humble derives a centre-cell collision shortcut from InflationLayer
    # entries in plugins. A 0.8 m field cannot justify skipping a larger polygon.
    # Native post-filters retain inflation while Smac checks the full footprint.
    keepout_layer = {
        "filters": (["keepout_filter"] if contract["keepout_enabled"] else []) + ["inflation_layer"],
        "inflation_layer": dict(inflation),
    }
    if contract["keepout_enabled"]:
        keepout_layer["keepout_filter"] = {
            "plugin": "nav2_costmap_2d::KeepoutFilter",
            "enabled": True,
            "filter_info_topic": contract["keepout_filter_info_topic"],
        }
    managed_nodes = [
        "forklift_navigation_control_odometry", "map_server",
    ]
    if contract["keepout_enabled"]:
        managed_nodes += ["forklift_keepout_mask", "costmap_filter_info_server"]
    managed_nodes += [
        "planner_server", "controller_server", "behavior_server",
        "bt_navigator", "velocity_smoother", "forklift_navigation_intent",
    ]
    return {
        "map_server": {"ros__parameters": {
            "use_sim_time": False,
            "yaml_filename": str(contract["map_yaml"]),
            "topic_name": contract["map_topic"],
        }},
        "planner_server": {"ros__parameters": {
            "use_sim_time": False,
            "expected_planner_frequency": contract["replan_frequency_hz"],
            "planner_plugins": ["GridBased"],
            "GridBased": {
                "plugin": "nav2_smac_planner/SmacPlannerHybrid",
                "downsample_costmap": contract["planner_downsampling_factor"] > 1,
                "downsampling_factor": contract["planner_downsampling_factor"],
                "allow_unknown": False,
                "max_iterations": contract["planner_max_iterations"],
                "max_on_approach_iterations": contract["planner_max_on_approach_iterations"],
                "max_planning_time": contract["planner_max_time_s"],
                "motion_model_for_search": contract["motion_model"],
                "angle_quantization_bins": contract["angle_quantization_bins"],
                "analytic_expansion_ratio": contract["analytic_expansion_ratio"],
                "analytic_expansion_max_length": contract["analytic_expansion_max_length_m"],
                "minimum_turning_radius": contract["turning_radius_m"],
                "reverse_penalty": contract["reverse_penalty"],
                "change_penalty": contract["change_penalty"],
                "retrospective_penalty": contract["retrospective_penalty"],
                "non_straight_penalty": contract["non_straight_penalty"],
                "cost_penalty": contract["obstacle_cost_penalty"],
                "lookup_table_size": contract["lookup_table_size_m"],
                "tolerance": contract["goal_xy_tolerance_m"],
            },
        }},
        "controller_server": {"ros__parameters": {
            "use_sim_time": False,
            "controller_frequency": contract["controller_frequency_hz"],
            "odom_topic": contract["odom_topic"],
            "progress_checker_plugin": "progress_checker",
            "goal_checker_plugins": [
                "goal_checker", "docking_alignment_goal_checker", "parking_handoff_goal_checker"],
            "controller_plugins": ["FollowPath"],
            "progress_checker": {
                "plugin": "tjy_forklift_navigation::HoldAwareProgressChecker",
                "safety_gate_topic": contract["safety_gate_topic"],
                # ControllerServer supplies poses in the local costmap global
                # frame, which is odom for this rolling controller costmap.
                "expected_pose_frame": contract["odom_frame"],
                "expected_safety_frame": contract["base_frame"],
                "required_movement_radius_m": contract["progress_radius_m"],
                "movement_time_allowance_s": contract["progress_allowance_s"],
                "safety_gate_timeout_s": contract["safety_gate_timeout_s"],
            },
            "goal_checker": {
                "plugin": "nav2_controller::SimpleGoalChecker",
                "stateful": False,
                "xy_goal_tolerance": contract["goal_xy_tolerance_m"],
                "yaw_goal_tolerance": contract["goal_yaw_tolerance_rad"],
            },
            "docking_alignment_goal_checker": {
                "plugin": "nav2_controller::SimpleGoalChecker",
                "stateful": False,
                "xy_goal_tolerance": contract["docking_alignment_xy_tolerance_m"],
                # 最终航向由Pivot闭合；Nav2只负责到达审核后的map轴心，
                # 不在普通导航中虚构原地旋转动作。
                "yaw_goal_tolerance": contract["goal_yaw_tolerance_rad"],
            },
            "parking_handoff_goal_checker": {
                "plugin": "nav2_controller::SimpleGoalChecker",
                "stateful": False,
                "xy_goal_tolerance": contract["parking_handoff_xy_tolerance_m"],
                "yaw_goal_tolerance": contract["goal_yaw_tolerance_rad"],
            },
            "FollowPath": {
                "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
                "desired_linear_vel": contract["cruise_speed_mps"],
                "lookahead_dist": contract["lookahead_distance_m"],
                "min_lookahead_dist": contract["min_lookahead_distance_m"],
                "max_lookahead_dist": contract["max_lookahead_distance_m"],
                "lookahead_time": contract["lookahead_time_s"],
                "transform_tolerance": contract["transform_tolerance_s"],
                "use_velocity_scaled_lookahead_dist": False,
                "min_approach_linear_velocity": contract["precision_speed_min_mps"],
                "approach_velocity_scaling_dist": contract["approach_velocity_scaling_distance_m"],
                "use_collision_detection": True,
                "max_allowed_time_to_collision_up_to_carrot": contract["collision_time_horizon_s"],
                "use_regulated_linear_velocity_scaling": True,
                "regulated_linear_scaling_min_radius": contract["turning_radius_m"],
                "regulated_linear_scaling_min_speed": contract["precision_speed_min_mps"],
                "use_cost_regulated_linear_velocity_scaling": contract["cost_regulation_enabled"],
                "cost_scaling_dist": contract["cost_scaling_distance_m"],
                "cost_scaling_gain": contract["cost_scaling_gain"],
                "inflation_cost_scaling_factor": contract["inflation_cost_scaling_factor"],
                "max_angular_accel": contract["max_angular_acceleration_radps2"],
                # 站间导航允许上游Reeds-Shepp路径明确给出的倒车段；
                # 插叉和托盘附近精靠仍由Docking动作负责。
                "allow_reversing": True,
                "use_rotate_to_heading": False,
            },
        }},
        "local_costmap": {"local_costmap": {"ros__parameters": {
            "use_sim_time": False,
            "global_frame": contract["odom_frame"],
            "rolling_window": True,
            "width": int(contract["local_costmap_size_m"]),
            "height": int(contract["local_costmap_size_m"]),
            "update_frequency": float(contract["local_costmap_update_frequency_hz"]),
            "publish_frequency": float(contract["local_costmap_publish_frequency_hz"]),
            # The controller must see the same mapped walls as the planner.
            # Native StaticLayer transforms map into the rolling odom window.
            "plugins": ["static_layer", "obstacle_layer"],
            "static_layer": dict(static_layer),
            "obstacle_layer": {
                "plugin": "nav2_costmap_2d::ObstacleLayer",
                "enabled": True,
                "min_obstacle_height": contract["projected_scan_min_height_m"],
                # The planning footprint includes clearance space. Clearing its
                # interior would erase real obstacles outside the physical body.
                # C32 already removes vehicle/load returns before this layer.
                "footprint_clearing_enabled": False,
                "observation_sources": "c32_scan",
                "c32_scan": dict(observation),
            },
            **keepout_layer,
            **common_costmap,
        }}},
        "global_costmap": {"global_costmap": {"ros__parameters": {
            "use_sim_time": False,
            "global_frame": contract["map_frame"],
            "update_frequency": contract["global_costmap_update_frequency_hz"],
            "publish_frequency": contract["global_costmap_publish_frequency_hz"],
            "track_unknown_space": True,
            "plugins": ["static_layer", "obstacle_layer"],
            "static_layer": dict(static_layer),
            "obstacle_layer": {
                "plugin": "nav2_costmap_2d::ObstacleLayer",
                "enabled": True,
                "min_obstacle_height": contract["projected_scan_min_height_m"],
                # The planning footprint includes clearance space. Clearing its
                # interior would erase real obstacles outside the physical body.
                # C32 already removes vehicle/load returns before this layer.
                "footprint_clearing_enabled": False,
                "observation_sources": "c32_scan",
                "c32_scan": dict(observation),
            },
            **keepout_layer,
            **common_costmap,
        }}},
        "behavior_server": {"ros__parameters": {
            "use_sim_time": False,
            "costmap_topic": "local_costmap/costmap_raw",
            "footprint_topic": "local_costmap/published_footprint",
            "cycle_frequency": contract["controller_frequency_hz"],
            "behavior_plugins": ["wait"],
            "wait": {"plugin": "nav2_behaviors/Wait"},
            "global_frame": contract["odom_frame"],
            "robot_base_frame": contract["base_frame"],
            "transform_tolerance": contract["transform_tolerance_s"],
        }},
        "bt_navigator": {"ros__parameters": {
            "use_sim_time": False,
            "global_frame": contract["map_frame"],
            "robot_base_frame": contract["base_frame"],
            "odom_topic": contract["odom_topic"],
            "bt_loop_duration": contract["bt_loop_duration_ms"],
            # Original map waypoint handoff includes one planner cell so a
            # valid station arrival cannot wait on a zero-displacement plan.
            "goal_reached_tol": contract["navigation_handoff_xy_tolerance_m"],
            "default_server_timeout": contract["default_server_timeout_ms"],
            "wait_for_service_timeout": contract["wait_for_service_timeout_ms"],
            "default_nav_to_pose_bt_xml": str(bt_xml),
            # 本车任务只允许单目标导航。bt_navigator配置时仍会加载ThroughPoses
            # 文件，因此提供只含AlwaysFailure的树：误调用时立即失败，绝不
            # 计算路径、跟踪路径或发布车辆运动意图。
            "default_nav_through_poses_bt_xml": str(through_poses_bt_xml),
            "plugin_lib_names": list(_BT_PLUGIN_LIBRARIES),
        }},
        "bt_navigator_navigate_to_pose_rclcpp_node": {"ros__parameters": {"use_sim_time": False}},
        "velocity_smoother": {"ros__parameters": {
            "use_sim_time": False,
            "smoothing_frequency": contract["controller_frequency_hz"],
            # 线速度和角速度必须同比受加速度约束，否则从静止起步时会
            # 瞬间改变曲率，产生超过普通导航45度限制的虚假舵角。
            "scale_velocities": True,
            # 单舵轮低速反馈存在执行死区。开环平滑按上一条输出连续起坡，
            # 避免闭环每周期从零轮速重新起坡；反馈仍由控制Odometry独立监督。
            "feedback": "OPEN_LOOP",
            "max_velocity": [contract["cruise_speed_mps"], 0.0, contract["maximum_yaw_rate_radps"]],
            "min_velocity": [-contract["cruise_speed_mps"], 0.0, -contract["maximum_yaw_rate_radps"]],
            "max_accel": [contract["smoother_max_acceleration_mps2"], 0.0, contract["max_angular_acceleration_radps2"]],
            "max_decel": [contract["smoother_max_deceleration_mps2"], 0.0, -contract["max_angular_acceleration_radps2"]],
            "odom_topic": contract["odom_topic"],
            "odom_duration": contract["nav2_status_timeout_s"],
            "deadband_velocity": [0.0, 0.0, 0.0],
            "velocity_timeout": contract["cmd_vel_timeout_s"],
        }},
        "costmap_filter_info_server": {"ros__parameters": {
            "use_sim_time": False,
            "type": 0,
            "filter_info_topic": contract["keepout_filter_info_topic"],
            "mask_topic": contract["keepout_mask_topic"],
            "base": 0.0,
            "multiplier": 1.0,
        }},
        "lifecycle_manager": {"ros__parameters": {
            "use_sim_time": False,
            "autostart": autostart,
            # 两个叉车自定义生命周期节点不是nav2_util节点；关闭bond等待，
            # 其存活与新鲜度由Navigation聚合readiness统一监督。
            "bond_timeout": 0.0,
            "node_names": managed_nodes,
        }},
    }


def _enabled(value: str, name: str) -> bool:
    normalized = value.strip().lower()
    if normalized in ("true", "1"):
        return True
    if normalized in ("false", "0"):
        return False
    raise RuntimeError(f"{name} must be true/false")


def _preflight_packages() -> None:
    missing = []
    for package in _REQUIRED_PACKAGES:
        try:
            get_package_share_directory(package)
        except Exception:  # ament raises different lookup errors across Humble patch levels
            missing.append(package)
    if missing:
        raise RuntimeError("required official Humble Nav2 packages are missing: " + ", ".join(missing))


def _launch_setup(context):
    if not _enabled(LaunchConfiguration("start_navigation").perform(context), "start_navigation"):
        return []
    autostart = _enabled(LaunchConfiguration("autostart").perform(context), "autostart")
    orchestrate_children = _enabled(
        LaunchConfiguration("orchestrate_children").perform(context),
        "orchestrate_children",
    )
    if orchestrate_children and autostart:
        raise RuntimeError("orchestrate_children and autostart cannot both be true")
    # Complete dependency preflight occurs before constructing any Node action,
    # preventing a partially running navigation graph.
    _preflight_packages()
    # 生产入口固定读取已安装的三份权威YAML，不能通过launch参数旁路现场配置。
    # _resolve_runtime_contract仍保留显式路径参数，供离线测试验证候选配置。
    config_directory = Path(
        get_package_share_directory("tjy_forklift_config")
    ) / "config"
    contract = _resolve_runtime_contract(
        str(config_directory / "mission.yaml"),
        str(config_directory / "sensors.yaml"),
        str(config_directory / "vehicle.yaml"),
    )
    package_share = Path(get_package_share_directory("tjy_forklift_navigation"))
    bt_template = package_share / "behavior_trees" / "navigate_to_pose_wait_replan.xml.in"
    docking_bt_template = (
        package_share / "behavior_trees" /
        "navigate_to_docking_alignment_wait_replan.xml.in"
    )
    generated_directory = Path(tempfile.mkdtemp(prefix="tjy_forklift_nav2_"))
    bt_path = generated_directory / "navigate_to_pose_wait_replan.xml"
    through_poses_bt_path = generated_directory / "navigate_through_poses_rejected.xml"
    params_path = generated_directory / "nav2_runtime.yaml"
    docking_bt_path = contract["docking_alignment_bt_path"]
    parking_bt_path = contract["parking_handoff_bt_path"]
    if docking_bt_path == parking_bt_path:
        raise RuntimeError("parking and pallet alignment trees must have distinct paths")
    try:
        bt_path.write_text(
            _render_behavior_tree(bt_template.read_text(encoding="utf-8"), contract),
            encoding="utf-8",
        )
        through_poses_bt_path.write_text(
            _render_rejected_through_poses_tree(), encoding="utf-8"
        )
        docking_bt_path.write_text(
            _render_behavior_tree(
                docking_bt_template.read_text(encoding="utf-8"), contract
            ),
            encoding="utf-8",
        )
        parking_bt_path.write_text(
            _render_parking_handoff_tree(bt_template.read_text(encoding="utf-8"), contract),
            encoding="utf-8",
        )
        parameters = _render_nav2_parameters(
            contract, bt_path, autostart or orchestrate_children
        )
        rendered = yaml.dump(
            parameters, Dumper=_NoAliasDumper, sort_keys=False, allow_unicode=True)
        if "*id" in rendered:
            raise RuntimeError(
                "生成的 nav2 参数文件仍含 YAML 别名；ROS2 参数解析器不支持，"
                "会导致全部 nav2 节点启动崩溃")
        params_path.write_text(rendered, encoding="utf-8")
    except Exception:
        shutil.rmtree(generated_directory, ignore_errors=True)
        docking_bt_path.unlink(missing_ok=True)
        parking_bt_path.unlink(missing_ok=True)
        raise

    children = [
        LifecycleNode(
            namespace="",
            package="tjy_forklift_navigation",
            executable="forklift_control_odometry_node",
            name="forklift_navigation_control_odometry",
            output="screen",
        ),
        Node(package="nav2_map_server", executable="map_server", name="map_server", output="screen", parameters=[str(params_path)]),
    ]
    if contract["keepout_enabled"]:
        children += [
            LifecycleNode(
                namespace="",
                package="tjy_forklift_navigation",
                executable="forklift_keepout_mask_node",
                name="forklift_keepout_mask",
                output="screen",
                # This host delivered large raw costmaps over UDP while its
                # default SHM path stalled. Keep freshness checks on the same
                # native Nav2 snapshots, using Fast DDS's supported transport.
                additional_env={"FASTRTPS_DEFAULT_PROFILES_FILE": str(
                    config_directory / "control_udp_transport.xml")},
            ),
            Node(
                package="nav2_map_server",
                executable="costmap_filter_info_server",
                name="costmap_filter_info_server",
                output="screen",
                parameters=[str(params_path)],
            ),
        ]
    children += [
        Node(package="nav2_planner", executable="planner_server", name="planner_server", output="screen", parameters=[str(params_path)]),
        Node(
            package="nav2_controller", executable="controller_server", name="controller_server",
            output="screen", parameters=[str(params_path)],
            remappings=[("cmd_vel", contract["raw_cmd_vel_topic"])],
        ),
        Node(package="nav2_behaviors", executable="behavior_server", name="behavior_server", output="screen", parameters=[str(params_path)]),
        Node(package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator", output="screen", parameters=[str(params_path)]),
        Node(
            package="nav2_velocity_smoother", executable="velocity_smoother", name="velocity_smoother",
            output="screen", parameters=[str(params_path)],
            remappings=[
                ("cmd_vel", contract["raw_cmd_vel_topic"]),
                ("cmd_vel_smoothed", contract["cmd_vel_topic"]),
            ],
        ),
        LifecycleNode(
            namespace="",
            package="tjy_forklift_navigation",
            executable="forklift_navigation_intent_node",
            name="forklift_navigation_intent",
            output="screen",
        ),
    ]
    runtime = LifecycleNode(
        namespace="",
        package="tjy_forklift_navigation",
        executable="forklift_navigation_runtime_node",
        name="forklift_navigation_runtime",
        output="screen",
    )
    manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager",
        output="screen",
        additional_env={"FASTRTPS_DEFAULT_PROFILES_FILE": str(
            config_directory / "control_udp_transport.xml")},
        parameters=[str(params_path), {
            "autostart": True if orchestrate_children else ParameterValue(
                LaunchConfiguration("autostart"), value_type=bool
            )
        }],
    )

    def _cleanup(_context):
        shutil.rmtree(generated_directory, ignore_errors=True)
        docking_bt_path.unlink(missing_ok=True)
        parking_bt_path.unlink(missing_ok=True)
        return []

    cleanup = RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=_cleanup)]))
    if orchestrate_children:
        # 子进程必须在启动图中确定创建，不能依赖一次性ACTIVE边沿；系统繁忙时
        # launch事件可能先于处理器就绪而丢失。内层lifecycle_manager仍按固定
        # node_names顺序配置/激活，intent保持最后，Owner在其间持续PARK。
        return [*children, runtime, manager, cleanup]
    return [*children, runtime, manager, cleanup]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "start_navigation", default_value="false",
            description="Fail-closed enable; false constructs no ROS node.",
        ),
        DeclareLaunchArgument(
            "autostart", default_value="false",
            description="Lifecycle activation remains disabled until the live gate is accepted.",
        ),
        DeclareLaunchArgument(
            "orchestrate_children", default_value="false",
            description="Start the ordered Nav2 child graph only after aggregate ACTIVE.",
        ),
        OpaqueFunction(function=_launch_setup),
    ])
