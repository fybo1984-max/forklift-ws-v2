"""Default-disabled wrapper for the pinned official LeiShen C32 driver.

The disabled path only parses the authoritative sensor contract.  It neither
resolves the vendor package nor creates a ROS node, so it cannot open UDP.  An
enabled launch remains an attended field operation and accepts dependencies
only from the explicitly admitted prefix.
"""

from __future__ import annotations

import ipaddress
import math
from pathlib import Path
import re
import xml.etree.ElementTree as ET

from ament_index_python.packages import (
    PackageNotFoundError,
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import LogInfo
from launch_ros.actions import Node
import yaml


_PINNED_VENDOR_VERSION = "5.1.1"
_PINNED_VENDOR_COMMIT = "ecd9a836a922db714236aba7a0f54508adcb7e0e"
_DEPENDENCY_PACKAGES = ("lslidar_driver", "lslidar_msgs")
_ADMITTED_PREFIXES = (
    Path("/home/jetson/forklift_ws_v2/dependencies/install"),
)
_FORBIDDEN_PREFIXES = (
    Path("/home/jetson/auto_car_tjy"),
    Path("/home/jetson/Lslidar_ROS2"),
)
_DRIVER_KEYS = {
    "enabled",
    "lidar_type",
    "pcap",
    "packet_rate",
    "add_multicast",
    "group_ip",
    "use_time_service",
    "use_first_point_time",
    "use_absolute_time",
    "min_range",
    "max_range",
    "is_pretreatment",
    "x_offset",
    "y_offset",
    "z_offset",
    "roll",
    "pitch",
    "yaw",
    "read_once",
    "read_fast",
    "repeat_delay",
    "filter_angle_file",
    "angle_disable_min",
    "angle_disable_max",
    "pcl_type",
    "scan_num",
    "horizontal_angle_resolution",
    "publish_scan",
    "is_MatrixTransformation",
    "transform_main",
    "transform_imu",
}


def _mapping(value, path):
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} must be a mapping")
    return value


def _exact_keys(mapping, expected, path):
    if set(mapping) != expected:
        missing = sorted(expected - set(mapping))
        extra = sorted(set(mapping) - expected)
        raise RuntimeError(f"{path} keys mismatch: missing={missing}, extra={extra}")


def _bool(mapping, key, path):
    value = mapping.get(key)
    if type(value) is not bool:
        raise RuntimeError(f"{path}.{key} must be boolean")
    return value


def _number(mapping, key, path):
    value = mapping.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RuntimeError(f"{path}.{key} must be numeric")
    value = float(value)
    if not math.isfinite(value):
        raise RuntimeError(f"{path}.{key} must be finite")
    return value


def _integer(mapping, key, path):
    value = mapping.get(key)
    if type(value) is not int:
        raise RuntimeError(f"{path}.{key} must be an integer")
    return value


def _string(mapping, key, path):
    value = mapping.get(key)
    if not isinstance(value, str):
        raise RuntimeError(f"{path}.{key} must be a string")
    return value


def _ipv4(value, path):
    try:
        return str(ipaddress.IPv4Address(value))
    except ipaddress.AddressValueError as error:
        raise RuntimeError(f"{path} must be an IPv4 address") from error


def _topic(value, path):
    if re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", value) is None:
        raise RuntimeError(f"{path} must be a non-root absolute ROS topic")
    return value


def _frame(value, path):
    if re.fullmatch(r"[A-Za-z][A-Za-z0-9_/]*", value) is None:
        raise RuntimeError(f"{path} must be a relative ROS frame")
    return value


def _load_c32_driver_contract(path):
    """Parse and lock the C32 contract without ROS graph or network access."""
    try:
        root = _mapping(
            yaml.safe_load(Path(path).read_text(encoding="utf-8")), "root"
        )
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"cannot load sensors.yaml: {error}") from error

    c32 = _mapping(root.get("c32"), "c32")
    if c32.get("role") != "localization_mapping_global_and_local_planning":
        raise RuntimeError("c32.role cannot be expanded or reassigned")
    runtime = _mapping(c32.get("driver_runtime"), "c32.driver_runtime")
    _exact_keys(runtime, _DRIVER_KEYS, "c32.driver_runtime")

    contract = {
        "dds_transport": _string(c32, "dds_transport", "c32"),
        "enabled": _bool(runtime, "enabled", "c32.driver_runtime"),
        "lidar_type": _string(runtime, "lidar_type", "c32.driver_runtime"),
        "pcap": _string(runtime, "pcap", "c32.driver_runtime"),
        "packet_rate": _number(runtime, "packet_rate", "c32.driver_runtime"),
        "add_multicast": _bool(runtime, "add_multicast", "c32.driver_runtime"),
        "group_ip": _string(runtime, "group_ip", "c32.driver_runtime"),
        "use_time_service": _bool(runtime, "use_time_service", "c32.driver_runtime"),
        "use_first_point_time": _bool(
            runtime, "use_first_point_time", "c32.driver_runtime"
        ),
        "use_absolute_time": _bool(
            runtime, "use_absolute_time", "c32.driver_runtime"
        ),
        "min_range": _number(runtime, "min_range", "c32.driver_runtime"),
        "max_range": _number(runtime, "max_range", "c32.driver_runtime"),
        "is_pretreatment": _bool(
            runtime, "is_pretreatment", "c32.driver_runtime"
        ),
        "x_offset": _number(runtime, "x_offset", "c32.driver_runtime"),
        "y_offset": _number(runtime, "y_offset", "c32.driver_runtime"),
        "z_offset": _number(runtime, "z_offset", "c32.driver_runtime"),
        "roll": _number(runtime, "roll", "c32.driver_runtime"),
        "pitch": _number(runtime, "pitch", "c32.driver_runtime"),
        "yaw": _number(runtime, "yaw", "c32.driver_runtime"),
        "read_once": _bool(runtime, "read_once", "c32.driver_runtime"),
        "read_fast": _bool(runtime, "read_fast", "c32.driver_runtime"),
        "repeat_delay": _number(runtime, "repeat_delay", "c32.driver_runtime"),
        "filter_angle_file": _string(
            runtime, "filter_angle_file", "c32.driver_runtime"
        ),
        "angle_disable_min": _integer(
            runtime, "angle_disable_min", "c32.driver_runtime"
        ),
        "angle_disable_max": _integer(
            runtime, "angle_disable_max", "c32.driver_runtime"
        ),
        "pcl_type": _bool(runtime, "pcl_type", "c32.driver_runtime"),
        "scan_num": _integer(runtime, "scan_num", "c32.driver_runtime"),
        "horizontal_angle_resolution": _number(
            runtime, "horizontal_angle_resolution", "c32.driver_runtime"
        ),
        "publish_scan": _bool(runtime, "publish_scan", "c32.driver_runtime"),
        "is_MatrixTransformation": _bool(
            runtime, "is_MatrixTransformation", "c32.driver_runtime"
        ),
    }
    for key in ("transform_main", "transform_imu"):
        value = runtime.get(key)
        if not isinstance(value, list) or any(
            isinstance(item, bool)
            or not isinstance(item, (int, float))
            or not math.isfinite(float(item))
            for item in value
        ):
            raise RuntimeError(f"c32.driver_runtime.{key} must be a finite sequence")
        contract[key] = [float(item) for item in value]

    contract["device_ip"] = _ipv4(_string(c32, "device_ip", "c32"), "c32.device_ip")
    if contract["dds_transport"] not in ("default", "udp"):
        raise RuntimeError("c32.dds_transport must be default or udp")
    contract["frame_id"] = _frame(_string(c32, "frame_id", "c32"), "c32.frame_id")
    contract["raw_pointcloud_topic"] = _topic(
        _string(c32, "raw_pointcloud_topic", "c32"),
        "c32.raw_pointcloud_topic",
    )
    contract["msop_port"] = _integer(c32, "msop_port", "c32")
    contract["difop_port"] = _integer(c32, "difop_port", "c32")

    _ipv4(contract["group_ip"], "c32.driver_runtime.group_ip")
    if contract["add_multicast"]:
        raise RuntimeError("C32 production wrapper does not admit multicast mode")
    if not 1 <= contract["msop_port"] <= 65535 or not 1 <= contract["difop_port"] <= 65535:
        raise RuntimeError("C32 UDP ports must be within 1..65535")
    if contract["msop_port"] == contract["difop_port"]:
        raise RuntimeError("C32 MSOP and DIFOP ports must be distinct")
    if contract["packet_rate"] <= 0.0:
        raise RuntimeError("C32 packet_rate must be positive")
    if contract["min_range"] < 0.0 or contract["max_range"] <= contract["min_range"]:
        raise RuntimeError("C32 range limits are contradictory")
    if not 0.0 < contract["horizontal_angle_resolution"] <= 360.0:
        raise RuntimeError("C32 scan geometry is invalid")

    # 这些是V2组合方式与驱动协议的不变量，不是现场参数镜像：
    # C32必须使用实时CX输入、点级相对时间，且安装外参和LaserScan分别由
    # 静态TF与官方投影链负责。
    if contract["lidar_type"] != "CX" or contract["pcap"] != "":
        raise RuntimeError("C32 production wrapper accepts only live CX input")
    if (
        contract["use_time_service"]
        or not contract["use_first_point_time"]
        or contract["use_absolute_time"]
    ):
        raise RuntimeError("C32 point timing is incompatible with the admitted contract")
    if contract["is_pretreatment"] or any(
        contract[key] != 0.0
        for key in ("x_offset", "y_offset", "z_offset", "roll", "pitch", "yaw")
    ):
        raise RuntimeError("C32 mounting transform must remain owned by static TF")
    if contract["read_once"] or contract["read_fast"]:
        raise RuntimeError("C32 production wrapper cannot use replay read modes")
    if (
        contract["repeat_delay"] != 0.0
        or contract["filter_angle_file"] != ""
        or contract["angle_disable_min"] != 0
        or contract["angle_disable_max"] != 0
        or contract["scan_num"] != 0
    ):
        raise RuntimeError("C32 unreviewed replay or angle-filter mode is enabled")
    if contract["pcl_type"] or contract["publish_scan"]:
        raise RuntimeError("C32 output type and LaserScan ownership changed")
    if (
        contract["is_MatrixTransformation"]
        or contract["transform_main"]
        or contract["transform_imu"]
    ):
        raise RuntimeError("C32 driver matrix transform must remain disabled")
    return contract


def _driver_parameters(contract):
    """Return the active CX parameters; disabled matrices stay YAML-validated."""
    parameters = {
        key: value
        for key, value in contract.items()
        if key
        not in {
            "enabled",
            "dds_transport",
            "raw_pointcloud_topic",
            # Humble无法给空数组推断参数类型。矩阵开关已明确为false，
            # 因此不传这两个被禁用的数组，避免启动前类型解析失败。
            "transform_main",
            "transform_imu",
        }
    }
    parameters["pointcloud_topic"] = contract["raw_pointcloud_topic"]
    return parameters


def _is_within(path, root):
    try:
        path.relative_to(root)
        return True
    except ValueError:
        return False


def _validate_dependency_prefixes(prefixes, admitted_prefixes=_ADMITTED_PREFIXES):
    resolved = {name: Path(value).resolve() for name, value in prefixes.items()}
    if set(resolved) != set(_DEPENDENCY_PACKAGES):
        raise RuntimeError("both lslidar_driver and lslidar_msgs are required")
    if len(set(resolved.values())) != 1:
        raise RuntimeError("lslidar_driver and lslidar_msgs must share one admitted prefix")
    for name, prefix in resolved.items():
        if any(_is_within(prefix, root) for root in _FORBIDDEN_PREFIXES):
            raise RuntimeError(f"{name} resolves to prohibited legacy prefix {prefix}")
        if not any(_is_within(prefix, Path(root).resolve()) for root in admitted_prefixes):
            raise RuntimeError(f"{name} resolves to non-admitted prefix {prefix}")
        package_xml = prefix / "share" / name / "package.xml"
        try:
            version = ET.parse(package_xml).getroot().findtext("version")
        except (OSError, ET.ParseError) as error:
            raise RuntimeError(f"cannot verify {name} package metadata: {error}") from error
        if version != _PINNED_VENDOR_VERSION:
            raise RuntimeError(
                f"{name} version {version!r} is not pinned {_PINNED_VENDOR_VERSION}"
            )
    return resolved


def _resolve_admitted_dependencies():
    prefixes = {}
    try:
        for package in _DEPENDENCY_PACKAGES:
            prefixes[package] = get_package_prefix(package)
    except PackageNotFoundError as error:
        raise RuntimeError(
            "C32 driver dependency is absent; build dependencies/lslidar.repos at "
            f"commit {_PINNED_VENDOR_COMMIT} into the admitted dependency prefix"
        ) from error
    return _validate_dependency_prefixes(prefixes)


def generate_launch_description():
    sensor_path = (
        Path(get_package_share_directory("tjy_forklift_config"))
        / "config"
        / "sensors.yaml"
    )
    contract = _load_c32_driver_contract(sensor_path)
    if not contract["enabled"]:
        return LaunchDescription(
            [LogInfo(msg="C32 UDP driver is locked by sensors.yaml")]
        )

    # Dependency resolution is deliberately after the disabled return. Thus a
    # normal offline bringup cannot accidentally discover a legacy overlay.
    _resolve_admitted_dependencies()
    return LaunchDescription(
        [
            Node(
                package="lslidar_driver",
                executable="lslidar_driver_node",
                namespace="cx",
                name="lslidar_driver_node",
                additional_env=({"FASTRTPS_DEFAULT_PROFILES_FILE": str(
                    sensor_path.with_name("control_udp_transport.xml"))}
                    if contract["dds_transport"] == "udp" else {}),
                parameters=[_driver_parameters(contract)],
                output="screen",
            )
        ]
    )
