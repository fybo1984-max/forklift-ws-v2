import importlib.util
from pathlib import Path
import sys

from launch_ros.actions import Node
import pytest
import yaml


sys.dont_write_bytecode = True
SOURCE_DIR = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = Path(__file__).resolve().parents[3]
SENSOR_PATH = WORKSPACE_ROOT / "config" / "sensors.yaml"


def _module():
    path = SOURCE_DIR / "launch" / "d435i_driver.launch.py"
    spec = importlib.util.spec_from_file_location("d435i_driver", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _candidate(tmp_path, key, value):
    root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    root["d435i"]["driver_runtime"][key] = value
    path = tmp_path / "sensors.yaml"
    path.write_text(yaml.safe_dump(root), encoding="utf-8")
    return path


def _pipeline_candidate(tmp_path, target_value):
    root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    camera = root["d435i"]
    camera["production_pipeline"]["enabled"] = True
    camera["driver_runtime"].update(
        enabled=True, serial_no="reviewed-serial", pointcloud_enabled=True
    )
    camera["precision_docking_enabled"] = True
    camera["extrinsic_status"] = "field_revalidated_for_precision_use"
    camera["precision_observation"].update(
        target_admitted=True,
        desired_face_longitudinal_m=target_value,
        desired_face_lateral_m=0.0,
        desired_face_yaw_rad=0.0,
        evidence_status="field_accepted",
    )
    path = tmp_path / "pipeline_sensors.yaml"
    path.write_text(yaml.safe_dump(root), encoding="utf-8")
    return path


def test_installed_runtime_is_admitted_and_renders_official_arguments():
    module = _module()
    contract = module._load_d435i_contract(SENSOR_PATH)
    assert contract["enabled"] is True
    assert contract["serial_no"] == "348122072227"
    parameters = module._node_parameters(contract)
    assert parameters["serial_no"] == "_348122072227"
    assert parameters["camera_name"] == "d435i"
    assert parameters["base_frame_id"] == "link"
    assert parameters["enable_color"] is True
    assert parameters["enable_depth"] is True
    assert parameters["enable_gyro"] is False
    assert parameters["enable_accel"] is False
    assert parameters["unite_imu_method"] == 0
    assert parameters["pointcloud__neon_.enable"] is True
    assert parameters["pointcloud__neon_.stream_filter"] == 2
    assert parameters["publish_tf"] is True


@pytest.mark.parametrize(
    "key,value",
    [
        ("camera_name", "camera"),
        ("base_frame_id", "d435i_link"),
        ("pointcloud_enabled", False),
        ("initial_reset", True),
        ("unite_imu_method", 2),
    ],
)
def test_unsafe_or_unidentified_runtime_is_rejected(tmp_path, key, value):
    module = _module()
    with pytest.raises(RuntimeError):
        module._load_d435i_contract(_candidate(tmp_path, key, value))


def test_enabled_runtime_requires_installed_camera_identity(tmp_path):
    module = _module()
    root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    runtime = root["d435i"]["driver_runtime"]
    runtime["enabled"] = True
    runtime["serial_no"] = ""
    path = tmp_path / "unidentified_sensors.yaml"
    path.write_text(yaml.safe_dump(root), encoding="utf-8")
    with pytest.raises(RuntimeError):
        module._load_d435i_contract(path)


def test_disabled_launch_does_not_resolve_realsense_or_create_include(monkeypatch, tmp_path):
    module = _module()
    share = tmp_path / "share"
    config = share / "config"
    config.mkdir(parents=True)
    root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    root["d435i"]["production_pipeline"]["enabled"] = False
    root["d435i"]["driver_runtime"]["enabled"] = False
    root["d435i"]["driver_runtime"]["pointcloud_enabled"] = False
    (config / "sensors.yaml").write_text(yaml.safe_dump(root), encoding="utf-8")
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(share))
    monkeypatch.setattr(
        module,
        "_resolve_admitted_dependency",
        lambda: (_ for _ in ()).throw(AssertionError("dependency lookup occurred")),
    )
    description = module.generate_launch_description()
    assert not any(
        isinstance(entity, Node)
        for entity in description.entities
    )


@pytest.mark.parametrize("target_value", [None, 10.01])
def test_pointcloud_launch_revalidates_complete_bounded_target(tmp_path, target_value):
    with pytest.raises(RuntimeError):
        _module()._load_d435i_contract(_pipeline_candidate(tmp_path, target_value))


def test_wrapper_has_no_legacy_rsusb_or_vehicle_output_path():
    text = (SOURCE_DIR / "launch" / "d435i_driver.launch.py").read_text(
        encoding="utf-8"
    )
    for forbidden in (
        "realsense-rsusb",
        "LD_LIBRARY_PATH",
        "/home/jetson/auto_car_tjy",
        "VehicleIntent",
        "can_steering",
        "can_drive_lift",
    ):
        assert forbidden not in text
