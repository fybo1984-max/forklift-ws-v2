"""Default-locked three-OLEI receive and near-field safety composition."""

from __future__ import annotations

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import LifecycleNode
import yaml


def _mapping(value, path):
    if not isinstance(value, dict):
        raise RuntimeError(f"{path} must be a mapping")
    return value


def _absolute_topic(value, path):
    if (
        not isinstance(value, str)
        or len(value) < 2
        or not value.startswith("/")
        or value.endswith("/")
        or "//" in value
        or any(character.isspace() for character in value)
    ):
        raise RuntimeError(f"{path} must be an absolute ROS topic")
    return value


def _load_yaml(path, name):
    try:
        return _mapping(yaml.safe_load(Path(path).read_text(encoding="utf-8")), name)
    except (OSError, yaml.YAMLError) as error:
        raise RuntimeError(f"cannot load {name}: {error}") from error


def _load_near_field_contract(sensor_path, vehicle_path):
    """Validate launch ownership without creating ROS nodes or opening devices."""
    sensors_root = _load_yaml(sensor_path, "sensors.yaml")
    near = _mapping(sensors_root.get("olei_near_field"), "olei_near_field")
    udp = _mapping(near.get("udp_runtime"), "olei_near_field.udp_runtime")
    enabled = udp.get("enabled")
    if type(enabled) is not bool:
        raise RuntimeError("olei_near_field.udp_runtime.enabled must be boolean")
    if not enabled:
        # The installed configuration stops here: no lifecycle process, ROS
        # graph, UDP socket, CAN process or SafetyGate publisher is created.
        return {"enabled": False}

    if (
        near.get("role") != "near_field_safety_only"
        or near.get("localization_source") is not False
        or near.get("global_planning_source") is not False
    ):
        raise RuntimeError("OLEI sensors must remain near-field safety inputs only")

    entries = near.get("sensors")
    if not isinstance(entries, list) or len(entries) != 3:
        raise RuntimeError("near-field launch requires exactly three OLEI sensors")
    names = []
    frames = []
    scan_topics = []
    health_topics = []
    endpoints = []
    for index, entry_value in enumerate(entries):
        entry = _mapping(entry_value, f"olei_near_field.sensors[{index}]")
        name = entry.get("name")
        frame = entry.get("frame_id")
        device_ip = entry.get("device_ip")
        destination_ip = entry.get("destination_ip")
        destination_port = entry.get("destination_port")
        if not isinstance(name, str) or not name:
            raise RuntimeError(f"OLEI sensor {index} has no name")
        if not isinstance(frame, str) or not frame or frame.startswith("/"):
            raise RuntimeError(f"OLEI sensor {name} has an invalid frame")
        if not isinstance(device_ip, str) or not isinstance(destination_ip, str):
            raise RuntimeError(f"OLEI sensor {name} has an invalid network identity")
        if isinstance(destination_port, bool) or not isinstance(destination_port, int):
            raise RuntimeError(f"OLEI sensor {name} has an invalid destination port")
        names.append(name)
        frames.append(frame)
        scan_topics.append(_absolute_topic(entry.get("topic"), f"{name}.topic"))
        health_topics.append(
            _absolute_topic(entry.get("health_topic"), f"{name}.health_topic")
        )
        endpoints.append((device_ip, destination_ip, destination_port))

    if (
        set(names) != {"front_left", "front_right", "fork"}
        or len(set(frames)) != 3
        or len(set(scan_topics)) != 3
        or len(set(health_topics)) != 3
        or len(set(endpoints)) != 3
    ):
        raise RuntimeError("three OLEI identities, frames, topics and endpoints must be unique")

    vehicle = _load_yaml(vehicle_path, "vehicle.yaml")
    can = _mapping(vehicle.get("can"), "can")
    owner_ros = _mapping(can.get("owner_ros"), "can.owner_ros")
    owner_topics = {
        "safety_gate": _absolute_topic(
            owner_ros.get("safety_gate_topic"), "can.owner_ros.safety_gate_topic"
        ),
        "safety_context": _absolute_topic(
            owner_ros.get("safety_context_topic"),
            "can.owner_ros.safety_context_topic",
        ),
        "hardware_feedback": _absolute_topic(
            owner_ros.get("hardware_feedback_topic"),
            "can.owner_ros.hardware_feedback_topic",
        ),
    }
    all_topics = scan_topics + health_topics + list(owner_topics.values())
    if len(set(all_topics)) != len(all_topics):
        raise RuntimeError("near-field sensor and owner topics must not alias")

    return {
        "enabled": True,
        "scan_topics": tuple(scan_topics),
        "health_topics": tuple(health_topics),
        **owner_topics,
    }


def generate_launch_description():
    config_share = Path(get_package_share_directory("tjy_forklift_config"))
    sensor_path = config_share / "config" / "sensors.yaml"
    vehicle_path = config_share / "config" / "vehicle.yaml"
    contract = _load_near_field_contract(sensor_path, vehicle_path)
    if not contract["enabled"]:
        return LaunchDescription()

    olei = LifecycleNode(
        package="tjy_forklift_sensors",
        executable="forklift_olei_udp_node",
        name="forklift_olei_udp",
        namespace="/",
        output="screen",
    )
    safety = LifecycleNode(
        package="tjy_forklift_safety",
        executable="forklift_near_field_safety_node",
        name="forklift_near_field_safety",
        namespace="/",
        output="screen",
    )
    # No transition is emitted. OLEI activation is the only operation that may
    # open its three receive-only sockets; safety activation is separately
    # ordered after fresh owner context/feedback and scans are observable.
    return LaunchDescription([olei, safety])
