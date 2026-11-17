"""Strict sensors.yaml wrapper for the admitted official RealSense driver."""

from __future__ import annotations

import math
from pathlib import Path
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


_DEPENDENCY_PACKAGES = ("realsense2_camera", "realsense2_camera_msgs")
_ADMITTED_PREFIX = Path("/opt/ros/humble")
_ADMITTED_VERSION = "4.57.7"
_RUNTIME_KEYS = {
    "enabled",
    "camera_namespace",
    "camera_name",
    "serial_no",
    "usb_port_id",
    "device_type",
    "base_frame_id",
    "initial_reset",
    "enable_color",
    "color_profile",
    "color_format",
    "enable_depth",
    "depth_profile",
    "depth_format",
    "enable_infra",
    "enable_infra1",
    "enable_infra2",
    "enable_gyro",
    "enable_accel",
    "unite_imu_method",
    "enable_sync",
    "publish_tf",
    "tf_publish_rate_hz",
    "pointcloud_enabled",
    "pointcloud_stream_filter",
    "pointcloud_stream_index_filter",
    "pointcloud_ordered",
    "pointcloud_allow_no_texture_points",
    "align_depth",
    "diagnostics_period_s",
    "wait_for_device_timeout_s",
    "reconnect_timeout_s",
}


def _mapping(value, path):
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} must be a mapping")
    return value


def _bool(mapping, key, path):
    value = mapping.get(key)
    if type(value) is not bool:
        raise RuntimeError(f"{path}.{key} must be boolean")
    return value


def _string(mapping, key, path):
    value = mapping.get(key)
    if not isinstance(value, str):
        raise RuntimeError(f"{path}.{key} must be a string")
    return value


def _integer(mapping, key, path):
    value = mapping.get(key)
    if type(value) is not int:
        raise RuntimeError(f"{path}.{key} must be an integer")
    return value


def _number(mapping, key, path):
    value = mapping.get(key)
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise RuntimeError(f"{path}.{key} must be numeric")
    value = float(value)
    if not math.isfinite(value):
        raise RuntimeError(f"{path}.{key} must be finite")
    return value


def _load_d435i_contract(path):
    """Load the complete acquisition boundary without touching USB or ROS."""
    try:
        root = _mapping(
            yaml.safe_load(Path(path).read_text(encoding="utf-8")), "root"
        )
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"cannot load sensors.yaml: {error}") from error
    camera = _mapping(root.get("d435i"), "d435i")
    if camera.get("role") != "pallet_observation_and_optional_near_field_depth":
        raise RuntimeError("D435i role cannot be expanded")
    runtime = _mapping(camera.get("driver_runtime"), "d435i.driver_runtime")
    pipeline = _mapping(
        camera.get("production_pipeline"), "d435i.production_pipeline"
    )
    if set(pipeline) != {"enabled"}:
        raise RuntimeError("d435i.production_pipeline must contain only enabled")
    if set(runtime) != _RUNTIME_KEYS:
        raise RuntimeError("d435i.driver_runtime must contain exactly the reviewed keys")

    string_keys = (
        "camera_namespace",
        "camera_name",
        "serial_no",
        "usb_port_id",
        "device_type",
        "base_frame_id",
        "color_profile",
        "color_format",
        "depth_profile",
        "depth_format",
    )
    bool_keys = (
        "enabled",
        "initial_reset",
        "enable_color",
        "enable_depth",
        "enable_infra",
        "enable_infra1",
        "enable_infra2",
        "enable_gyro",
        "enable_accel",
        "enable_sync",
        "publish_tf",
        "pointcloud_enabled",
        "pointcloud_ordered",
        "pointcloud_allow_no_texture_points",
        "align_depth",
    )
    integer_keys = (
        "unite_imu_method",
        "pointcloud_stream_filter",
        "pointcloud_stream_index_filter",
    )
    number_keys = (
        "tf_publish_rate_hz",
        "diagnostics_period_s",
        "wait_for_device_timeout_s",
        "reconnect_timeout_s",
    )
    contract = {
        key: _string(runtime, key, "d435i.driver_runtime") for key in string_keys
    }
    contract.update(
        {key: _bool(runtime, key, "d435i.driver_runtime") for key in bool_keys}
    )
    contract.update(
        {key: _integer(runtime, key, "d435i.driver_runtime") for key in integer_keys}
    )
    contract.update(
        {key: _number(runtime, key, "d435i.driver_runtime") for key in number_keys}
    )
    contract["pipeline_enabled"] = _bool(
        pipeline, "enabled", "d435i.production_pipeline"
    )

    if contract["enabled"] and not contract["serial_no"]:
        raise RuntimeError("D435i serial_no is required before USB acquisition")
    reviewed = {
        "camera_namespace": "forklift",
        "camera_name": "d435i",
        "device_type": "d435i",
        "base_frame_id": "link",
        "initial_reset": False,
        "enable_color": True,
        "color_profile": "0,0,0",
        "color_format": "RGB8",
        "enable_depth": True,
        "depth_profile": "0,0,0",
        "depth_format": "Z16",
        "enable_infra": False,
        "enable_infra1": False,
        "enable_infra2": False,
        "enable_gyro": False,
        "enable_accel": False,
        "unite_imu_method": 0,
        "enable_sync": False,
        "publish_tf": True,
        "tf_publish_rate_hz": 0.0,
        "pointcloud_stream_filter": 2,
        "pointcloud_stream_index_filter": 0,
        "pointcloud_ordered": False,
        "pointcloud_allow_no_texture_points": False,
        "align_depth": False,
    }
    for key, expected in reviewed.items():
        if contract[key] != expected:
            raise RuntimeError(f"d435i.driver_runtime.{key} is outside the reviewed contract")
    if contract["pointcloud_enabled"] != contract["pipeline_enabled"]:
        raise RuntimeError(
            "D435i point cloud may be enabled only by the complete production pipeline"
        )
    if contract["pipeline_enabled"]:
        precision = _mapping(
            camera.get("precision_observation"), "d435i.precision_observation"
        )
        if (
            not contract["enabled"]
            or camera.get("precision_docking_enabled") is not True
            or precision.get("target_admitted") is not True
            or camera.get("extrinsic_status")
            != "field_revalidated_for_precision_use"
            or precision.get("evidence_status") != "field_accepted"
        ):
            raise RuntimeError(
                "D435i point-cloud acquisition requires the fully admitted typed pipeline"
            )
        target = {
            key: _number(precision, key, "d435i.precision_observation")
            for key in (
                "desired_face_longitudinal_m",
                "desired_face_lateral_m",
                "desired_face_yaw_rad",
            )
        }
        if (
            abs(target["desired_face_longitudinal_m"]) > 10.0
            or abs(target["desired_face_lateral_m"]) > 10.0
            or abs(target["desired_face_yaw_rad"]) > math.pi
        ):
            raise RuntimeError("D435i desired-face target is outside bounded SI geometry")
    if contract["diagnostics_period_s"] < 0.0:
        raise RuntimeError("D435i diagnostics period cannot be negative")
    if contract["wait_for_device_timeout_s"] != -1.0 and contract[
        "wait_for_device_timeout_s"
    ] <= 0.0:
        raise RuntimeError("D435i device wait must be -1 or positive")
    if contract["reconnect_timeout_s"] <= 0.0:
        raise RuntimeError("D435i reconnect timeout must be positive")

    prefix = f"/{contract['camera_namespace']}/{contract['camera_name']}"
    expected_interfaces = {
        "frame_id": f"{contract['camera_name']}_{contract['base_frame_id']}",
        "color_image_topic": f"{prefix}/color/image_raw",
        "color_camera_info_topic": f"{prefix}/color/camera_info",
        "depth_image_topic": f"{prefix}/depth/image_rect_raw",
        "depth_camera_info_topic": f"{prefix}/depth/camera_info",
        "pointcloud_topic": f"{prefix}/depth/color/points",
        "imu_topic": f"{prefix}/imu",
    }
    for key, expected in expected_interfaces.items():
        if camera.get(key) != expected:
            raise RuntimeError(f"d435i.{key} does not match the RealSense namespace")
    return contract


def _node_parameters(contract):
    return {
        "camera_name": contract["camera_name"],
        # 官方驱动用前导下划线表示序列号选择条件；YAML仍保存真实序列号。
        "serial_no": f"_{contract['serial_no']}" if contract["serial_no"] else "",
        "usb_port_id": contract["usb_port_id"],
        "device_type": contract["device_type"],
        "base_frame_id": contract["base_frame_id"],
        "initial_reset": contract["initial_reset"],
        "enable_color": contract["enable_color"],
        "rgb_camera.color_profile": contract["color_profile"],
        "rgb_camera.color_format": contract["color_format"],
        "enable_depth": contract["enable_depth"],
        "depth_module.depth_profile": contract["depth_profile"],
        "depth_module.depth_format": contract["depth_format"],
        "enable_infra1": contract["enable_infra1"],
        "enable_infra2": contract["enable_infra2"],
        "enable_gyro": contract["enable_gyro"],
        "enable_accel": contract["enable_accel"],
        "unite_imu_method": contract["unite_imu_method"],
        "enable_sync": contract["enable_sync"],
        "publish_tf": contract["publish_tf"],
        "tf_publish_rate": contract["tf_publish_rate_hz"],
        # Jetson上的官方4.57.7 ARM构建把NEON点云滤镜注册为
        # pointcloud__neon_。官方rs_launch.py仍传pointcloud.*，会被静默忽略。
        # 这里仅适配该已锁定的官方二进制名称，数值仍全部来自sensors.yaml。
        "pointcloud__neon_.enable": contract["pointcloud_enabled"],
        "pointcloud__neon_.stream_filter": contract["pointcloud_stream_filter"],
        "pointcloud__neon_.stream_index_filter": contract[
            "pointcloud_stream_index_filter"
        ],
        "pointcloud__neon_.ordered_pc": contract["pointcloud_ordered"],
        "pointcloud__neon_.allow_no_texture_points": contract[
            "pointcloud_allow_no_texture_points"
        ],
        "align_depth.enable": contract["align_depth"],
        "diagnostics_period": contract["diagnostics_period_s"],
        "wait_for_device_timeout": contract["wait_for_device_timeout_s"],
        "reconnect_timeout": contract["reconnect_timeout_s"],
    }


def _resolve_admitted_dependency():
    prefixes = {}
    try:
        for package in _DEPENDENCY_PACKAGES:
            prefixes[package] = Path(get_package_prefix(package)).resolve()
    except PackageNotFoundError as error:
        raise RuntimeError("official Humble RealSense packages are missing") from error
    if (
        len(set(prefixes.values())) != 1
        or next(iter(prefixes.values())) != _ADMITTED_PREFIX
    ):
        raise RuntimeError("RealSense packages must resolve only from /opt/ros/humble")
    for package, prefix in prefixes.items():
        metadata = prefix / "share" / package / "package.xml"
        try:
            version = ET.parse(metadata).getroot().findtext("version")
        except (OSError, ET.ParseError) as error:
            raise RuntimeError(f"cannot verify {package}: {error}") from error
        if version != _ADMITTED_VERSION:
            raise RuntimeError(f"{package} version {version!r} is not admitted")
    return prefixes["realsense2_camera"] / "share" / "realsense2_camera"


def generate_launch_description():
    sensor_path = (
        Path(get_package_share_directory("tjy_forklift_config"))
        / "config"
        / "sensors.yaml"
    )
    contract = _load_d435i_contract(sensor_path)
    if not contract["enabled"]:
        return LaunchDescription(
            [LogInfo(msg="D435i USB driver is locked by sensors.yaml")]
        )

    _resolve_admitted_dependency()
    return LaunchDescription(
        [
            Node(
                package="realsense2_camera",
                executable="realsense2_camera_node",
                namespace=contract["camera_namespace"],
                name=contract["camera_name"],
                parameters=[_node_parameters(contract)],
                output="screen",
                arguments=["--ros-args", "--log-level", "info"],
                emulate_tty=True,
            )
        ]
    )
