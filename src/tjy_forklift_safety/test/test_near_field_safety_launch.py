import importlib.util
from pathlib import Path
import sys

from launch_ros.actions import LifecycleNode
import pytest
import yaml


sys.dont_write_bytecode = True
SOURCE_DIR = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = Path(__file__).resolve().parents[3]
SENSOR_PATH = WORKSPACE_ROOT / "config" / "sensors.yaml"
VEHICLE_PATH = WORKSPACE_ROOT / "config" / "vehicle.yaml"


def _module():
    path = SOURCE_DIR / "launch" / "near_field_safety.launch.py"
    spec = importlib.util.spec_from_file_location("near_field_safety_launch", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _config_share(tmp_path, sensor_root):
    share = tmp_path / "config_share"
    config = share / "config"
    config.mkdir(parents=True)
    (config / "sensors.yaml").write_text(
        yaml.safe_dump(sensor_root, sort_keys=False), encoding="utf-8"
    )
    (config / "vehicle.yaml").write_text(
        VEHICLE_PATH.read_text(encoding="utf-8"), encoding="utf-8"
    )
    return share


def test_installed_launch_is_empty_before_any_ros_or_udp_runtime(monkeypatch, tmp_path):
    module = _module()
    sensor_root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    sensor_root["olei_near_field"]["udp_runtime"]["enabled"] = False
    share = _config_share(tmp_path, sensor_root)
    lookups = []

    def package_share(package):
        lookups.append(package)
        assert package == "tjy_forklift_config"
        return str(share)

    monkeypatch.setattr(module, "get_package_share_directory", package_share)
    description = module.generate_launch_description()
    assert lookups == ["tjy_forklift_config"]
    assert not any(isinstance(entity, LifecycleNode) for entity in description.entities)


def test_admitted_contract_joins_three_scans_and_owner_feedback(tmp_path):
    module = _module()
    sensor_root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    sensor_root["olei_near_field"]["udp_runtime"]["enabled"] = True
    share = _config_share(tmp_path, sensor_root)
    contract = module._load_near_field_contract(
        share / "config" / "sensors.yaml", share / "config" / "vehicle.yaml"
    )
    assert contract["enabled"] is True
    assert contract["scan_topics"] == (
        "/forklift/olei/front_left/scan",
        "/forklift/olei/front_right/scan",
        "/forklift/olei/fork/scan",
    )
    assert contract["safety_context"] == "/forklift/safety/context"
    assert contract["hardware_feedback"] == "/forklift/hardware/feedback"
    assert contract["safety_gate"] == "/forklift/safety/gate"


def test_admitted_launch_has_one_receiver_and_one_gate_publisher(monkeypatch, tmp_path):
    module = _module()
    sensor_root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    sensor_root["olei_near_field"]["udp_runtime"]["enabled"] = True
    share = _config_share(tmp_path, sensor_root)
    monkeypatch.setattr(module, "get_package_share_directory", lambda _package: str(share))
    nodes = [
        entity
        for entity in module.generate_launch_description().entities
        if isinstance(entity, LifecycleNode)
    ]
    assert len(nodes) == 2
    text = (SOURCE_DIR / "launch" / "near_field_safety.launch.py").read_text(
        encoding="utf-8"
    )
    assert text.count('executable="forklift_olei_udp_node"') == 1
    assert text.count('executable="forklift_near_field_safety_node"') == 1


def test_contract_rejects_duplicate_scan_topic(tmp_path):
    module = _module()
    sensor_root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    sensor_root["olei_near_field"]["udp_runtime"]["enabled"] = True
    sensor_root["olei_near_field"]["sensors"][1]["topic"] = sensor_root[
        "olei_near_field"
    ]["sensors"][0]["topic"]
    share = _config_share(tmp_path, sensor_root)
    with pytest.raises(RuntimeError):
        module._load_near_field_contract(
            share / "config" / "sensors.yaml", share / "config" / "vehicle.yaml"
        )


def test_launch_contains_no_autostart_can_or_command_path():
    text = (SOURCE_DIR / "launch" / "near_field_safety.launch.py").read_text(
        encoding="utf-8"
    )
    for forbidden in (
        "ChangeState",
        "EmitEvent",
        "autostart",
        "forklift_can_owner_node",
        "VehicleIntent",
        "ControlAuthority",
        "/home/jetson/auto_car_tjy",
    ):
        assert forbidden not in text
