"""Default-disabled D435i acquisition-to-typed-geometry composition."""

from __future__ import annotations

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.parameter_descriptions import ParameterValue
import yaml


def _mapping(value, path):
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} must be a mapping")
    return value


def _load_pipeline_contract(path):
    """Validate the complete chain without resolving drivers or creating nodes."""
    try:
        root = _mapping(
            yaml.safe_load(Path(path).read_text(encoding="utf-8")), "root"
        )
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"cannot load sensors.yaml: {error}") from error

    camera = _mapping(root.get("d435i"), "d435i")
    pipeline = _mapping(
        camera.get("production_pipeline"), "d435i.production_pipeline"
    )
    if set(pipeline) != {"enabled"} or type(pipeline.get("enabled")) is not bool:
        raise RuntimeError("d435i.production_pipeline must contain one boolean enabled")
    if not pipeline["enabled"]:
        return {"enabled": False}

    runtime = _mapping(camera.get("driver_runtime"), "d435i.driver_runtime")
    precision = _mapping(
        camera.get("precision_observation"), "d435i.precision_observation"
    )
    detector = _mapping(camera.get("pallet_detector"), "d435i.pallet_detector")
    required_true = (
        runtime.get("enabled"),
        runtime.get("pointcloud_enabled"),
        camera.get("precision_docking_enabled"),
        precision.get("target_admitted"),
    )
    if any(value is not True for value in required_true):
        raise RuntimeError(
            "D435i pipeline requires acquisition, point cloud, precision and target gates"
        )
    if not isinstance(runtime.get("serial_no"), str) or not runtime["serial_no"]:
        raise RuntimeError("D435i pipeline requires the installed camera serial")
    if camera.get("extrinsic_status") != "field_revalidated_for_precision_use":
        raise RuntimeError("D435i pipeline requires a field-revalidated extrinsic")
    if precision.get("evidence_status") != "field_accepted":
        raise RuntimeError("D435i pipeline requires field-accepted observation evidence")

    target = {}
    for key in (
        "desired_face_longitudinal_m",
        "desired_face_lateral_m",
        "desired_face_yaw_rad",
    ):
        value = precision.get(key)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise RuntimeError(f"d435i.precision_observation.{key} must be numeric")
        if not math.isfinite(float(value)):
            raise RuntimeError(f"d435i.precision_observation.{key} must be finite")
        target[key] = float(value)
    if (
        abs(target["desired_face_longitudinal_m"]) > 10.0
        or abs(target["desired_face_lateral_m"]) > 10.0
        or abs(target["desired_face_yaw_rad"]) > math.pi
    ):
        raise RuntimeError("D435i desired-face target is outside bounded SI geometry")
    if precision.get("input_topic") != detector.get("output_topic"):
        raise RuntimeError("typed pallet-face topic does not join detector and adapter")
    if precision.get("expected_frame_id") != detector.get("output_frame_id"):
        raise RuntimeError("pallet-face frame does not join detector and adapter")
    return {"enabled": True}


def generate_launch_description():
    config_share = Path(get_package_share_directory("tjy_forklift_config"))
    sensor_path = config_share / "config" / "sensors.yaml"
    contract = _load_pipeline_contract(sensor_path)
    if not contract["enabled"]:
        # Return before resolving the sensor package, RealSense dependency, or
        # creating any lifecycle node. The installed configuration is inert.
        return LaunchDescription()

    sensors_share = Path(get_package_share_directory("tjy_forklift_sensors"))
    acquisition = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            str(sensors_share / "launch" / "d435i_driver.launch.py")
        )
    )
    detector = LifecycleNode(
        package="tjy_forklift_sensors",
        executable="forklift_d435i_pallet_detector_node",
        name="forklift_d435i_pallet_detector",
        namespace="/",
        output="screen",
        parameters=[{"activate_perception": ParameterValue(
            LaunchConfiguration("activate_perception"), value_type=bool)}],
    )
    geometry = LifecycleNode(
        package="tjy_forklift_sensors",
        executable="forklift_d435i_precision_observation_node",
        name="forklift_d435i_precision_observation",
        namespace="/",
        output="screen",
        parameters=[{"activate_perception": ParameterValue(
            LaunchConfiguration("activate_perception"), value_type=bool)}],
    )
    # Each producer owns its ordered native lifecycle startup. Production passes
    # the explicit flag, so no early transition event or service reply is needed.
    return LaunchDescription([
        DeclareLaunchArgument("activate_perception", default_value="false"),
        acquisition, detector, geometry,
    ])
