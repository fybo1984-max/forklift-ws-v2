"""C32 vehicle/ground filtering and official LaserScan projection chain.

This launch file never starts the C32 UDP driver.  Its only field parameters
come from the installed authoritative sensors.yaml.  The chain stays absent
from the ROS graph while pointcloud_to_scan.enabled is false.
"""

from __future__ import annotations

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node
import yaml


_PROJECTION_KEYS = {
    "enabled",
    "transform_tolerance_s",
    "queue_size",
    "min_height_m",
    "max_height_m",
    "angle_min_rad",
    "angle_max_rad",
    "angle_increment_rad",
    "scan_time_s",
    "range_min_m",
    "range_max_m",
    "use_inf",
    "inf_epsilon_m",
}


def _mapping(value, path):
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} must be a mapping")
    return value


def _finite_number(mapping, key, path):
    value = mapping.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RuntimeError(f"{path}.{key} must be numeric")
    value = float(value)
    if not math.isfinite(value):
        raise RuntimeError(f"{path}.{key} must be finite")
    return value


def _absolute_topic(value, path):
    if (
        not isinstance(value, str)
        or len(value) < 2
        or not value.startswith("/")
        or value.endswith("/")
    ):
        raise RuntimeError(f"{path} must be an absolute ROS topic")
    return value


def _relative_frame(value, path):
    if not isinstance(value, str) or not value or value.startswith("/"):
        raise RuntimeError(f"{path} must be a relative ROS frame")
    return value


def _load_c32_scan_contract(path):
    """Load only the strict projection contract; no ROS or device I/O occurs."""
    config_path = Path(path)
    try:
        root = _mapping(
            yaml.safe_load(config_path.read_text(encoding="utf-8")), "root"
        )
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"cannot load sensors.yaml: {error}") from error

    c32 = _mapping(root.get("c32"), "c32")
    if c32.get("role") != "localization_mapping_global_and_local_planning":
        raise RuntimeError("c32.role cannot be expanded or reassigned")
    if c32.get("dds_transport") not in ("default", "udp"):
        raise RuntimeError("c32.dds_transport must be default or udp")
    projection = _mapping(c32.get("pointcloud_to_scan"), "c32.pointcloud_to_scan")
    if set(projection) != _PROJECTION_KEYS:
        missing = sorted(_PROJECTION_KEYS - set(projection))
        extra = sorted(set(projection) - _PROJECTION_KEYS)
        raise RuntimeError(
            "c32.pointcloud_to_scan keys mismatch: "
            f"missing={missing}, extra={extra}"
        )
    enabled = projection["enabled"]
    use_inf = projection["use_inf"]
    if type(enabled) is not bool or type(use_inf) is not bool:
        raise RuntimeError("projection enabled/use_inf fields must be booleans")
    queue_size = projection["queue_size"]
    if type(queue_size) is not int or queue_size <= 0:
        raise RuntimeError("c32.pointcloud_to_scan.queue_size must be positive")

    ground = _mapping(c32.get("scan_ground_filter"), "c32.scan_ground_filter")
    if type(ground.get("enabled")) is not bool:
        raise RuntimeError("c32.scan_ground_filter.enabled must be boolean")
    ground_topic = _absolute_topic(
        ground.get("output_topic"), "c32.scan_ground_filter.output_topic"
    )

    contract = {
        "dds_transport": c32["dds_transport"],
        "enabled": enabled,
        "raw_topic": _absolute_topic(
            c32.get("raw_pointcloud_topic"), "c32.raw_pointcloud_topic"
        ),
        "filtered_topic": _absolute_topic(
            c32.get("filtered_pointcloud_topic"),
            "c32.filtered_pointcloud_topic",
        ),
        "scan_topic": _absolute_topic(c32.get("scan_topic"), "c32.scan_topic"),
        "scan_frame": _relative_frame(
            c32.get("scan_frame_id"), "c32.scan_frame_id"
        ),
        "queue_size": queue_size,
    }
    numeric_keys = (
        "transform_tolerance_s",
        "min_height_m",
        "max_height_m",
        "angle_min_rad",
        "angle_max_rad",
        "angle_increment_rad",
        "scan_time_s",
        "range_min_m",
        "range_max_m",
        "inf_epsilon_m",
    )
    contract.update(
        {
            key: _finite_number(projection, key, "c32.pointcloud_to_scan")
            for key in numeric_keys
        }
    )
    contract["use_inf"] = use_inf

    if not 0.0 <= contract["transform_tolerance_s"] <= contract["scan_time_s"]:
        raise RuntimeError("projection transform tolerance exceeds scan period")
    if not 0.0 <= contract["min_height_m"] < contract["max_height_m"]:
        raise RuntimeError("projection height interval is invalid")
    if not -math.pi <= contract["angle_min_rad"] < contract["angle_max_rad"] <= math.pi:
        raise RuntimeError("projection angle interval is invalid")
    if not 0.0 < contract["angle_increment_rad"] <= (
        contract["angle_max_rad"] - contract["angle_min_rad"]
    ):
        raise RuntimeError("projection angle increment is invalid")
    if contract["scan_time_s"] <= 0.0:
        raise RuntimeError("projection scan period must be positive")
    if not 0.0 < contract["range_min_m"] < contract["range_max_m"]:
        raise RuntimeError("projection range interval is invalid")
    if contract["inf_epsilon_m"] < 0.0:
        raise RuntimeError("projection infinity epsilon must be nonnegative")
    if len({contract["raw_topic"], contract["filtered_topic"],
            ground_topic, contract["scan_topic"]}) != 4:
        raise RuntimeError("C32 raw, filtered, ground-filtered and scan topics must be distinct")
    contract["scan_input_topic"] = ground_topic if ground["enabled"] else contract["filtered_topic"]
    return contract


def _upstream_parameters(contract):
    """Translate authoritative units to the official package parameter names."""
    return {
        "target_frame": contract["scan_frame"],
        "transform_tolerance": contract["transform_tolerance_s"],
        "queue_size": contract["queue_size"],
        "min_height": contract["min_height_m"],
        "max_height": contract["max_height_m"],
        "angle_min": contract["angle_min_rad"],
        "angle_max": contract["angle_max_rad"],
        "angle_increment": contract["angle_increment_rad"],
        "scan_time": contract["scan_time_s"],
        "range_min": contract["range_min_m"],
        "range_max": contract["range_max_m"],
        "use_inf": contract["use_inf"],
        "inf_epsilon": contract["inf_epsilon_m"],
    }


def generate_launch_description():
    config_share = Path(get_package_share_directory("tjy_forklift_config"))
    sensor_path = config_share / "config" / "sensors.yaml"
    contract = _load_c32_scan_contract(sensor_path)
    transport_environment = ({"FASTRTPS_DEFAULT_PROFILES_FILE": str(
        sensor_path.with_name("control_udp_transport.xml"))}
        if contract["dds_transport"] == "udp" else {})
    if not contract["enabled"]:
        return LaunchDescription(
            [LogInfo(msg="C32 scan projection is locked by sensors.yaml")]
        )

    # The C32 adapter owns vehicle/scan-ground filtering. The official projection
    # consumes the scan-only branch. Neither process opens the lidar UDP port.
    return LaunchDescription(
        [
            Node(
                package="tjy_forklift_sensors",
                executable="tjy_c32_self_filter",
                name="forklift_c32_self_filter",
                additional_env=transport_environment,
                output="screen",
            ),
            Node(
                package="pointcloud_to_laserscan",
                executable="pointcloud_to_laserscan_node",
                name="forklift_c32_scan_projection",
                additional_env=transport_environment,
                remappings=[
                    ("cloud_in", contract["scan_input_topic"]),
                    ("scan", contract["scan_topic"]),
                ],
                parameters=[_upstream_parameters(contract)],
                output="screen",
            ),
        ]
    )
