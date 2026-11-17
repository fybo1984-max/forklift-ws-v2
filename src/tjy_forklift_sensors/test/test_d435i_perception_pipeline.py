import importlib.util
from pathlib import Path
import sys

from launch import LaunchContext
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, RegisterEventHandler
from launch_ros.actions import LifecycleNode
import pytest
import yaml


sys.dont_write_bytecode = True
SOURCE_DIR = Path(__file__).resolve().parents[1]
WORKSPACE_ROOT = Path(__file__).resolve().parents[3]
SENSOR_PATH = WORKSPACE_ROOT / "config" / "sensors.yaml"


def _module():
    path = SOURCE_DIR / "launch" / "d435i_perception_pipeline.launch.py"
    spec = importlib.util.spec_from_file_location("d435i_perception_pipeline", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _candidate(tmp_path, mutate):
    root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    mutate(root["d435i"])
    path = tmp_path / "sensors.yaml"
    path.write_text(yaml.safe_dump(root), encoding="utf-8")
    return path


def _admitted_candidate(tmp_path, target_value):
    def mutate(camera):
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

    return _candidate(tmp_path, mutate)


def test_installed_pipeline_is_explicitly_enabled():
    contract = _module()._load_pipeline_contract(SENSOR_PATH)
    assert contract == {"enabled": True}


def test_partial_pipeline_enable_fails_closed(tmp_path):
    path = _candidate(
        tmp_path,
        lambda camera: camera["driver_runtime"].update(enabled=False),
    )
    with pytest.raises(RuntimeError):
        _module()._load_pipeline_contract(path)


@pytest.mark.parametrize("target_value", [None, 10.01])
def test_pipeline_rejects_missing_or_unbounded_target(tmp_path, target_value):
    with pytest.raises(RuntimeError):
        _module()._load_pipeline_contract(_admitted_candidate(tmp_path, target_value))


def test_disabled_launch_creates_no_include_or_lifecycle_node(monkeypatch, tmp_path):
    module = _module()
    share = tmp_path / "config_share"
    config = share / "config"
    config.mkdir(parents=True)
    root = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    root["d435i"]["production_pipeline"]["enabled"] = False
    (config / "sensors.yaml").write_text(yaml.safe_dump(root), encoding="utf-8")
    lookups = []

    def package_share(package):
        lookups.append(package)
        if package != "tjy_forklift_config":
            raise AssertionError("disabled launch resolved a runtime dependency")
        return str(share)

    monkeypatch.setattr(module, "get_package_share_directory", package_share)
    description = module.generate_launch_description()
    assert lookups == ["tjy_forklift_config"]
    assert not any(
        isinstance(entity, (IncludeLaunchDescription, LifecycleNode))
        for entity in description.entities
    )


def test_pipeline_default_is_inert_and_has_no_vehicle_output_path():
    description = _module().generate_launch_description()
    argument = next(e for e in description.entities if isinstance(e, DeclareLaunchArgument))
    assert argument.name == "activate_perception"
    context = LaunchContext()
    argument.execute(context)
    assert context.launch_configurations['activate_perception'] == 'false'
    handlers = [e for e in description.entities if isinstance(e, RegisterEventHandler)]
    assert handlers == []
    text = (
        SOURCE_DIR / "launch" / "d435i_perception_pipeline.launch.py"
    ).read_text(encoding="utf-8")
    for forbidden in (
        "VehicleIntent",
        "ControlAuthority",
        "can_steering",
        "can_drive_lift",
        "/home/jetson/auto_car_tjy",
        "0.425",
    ):
        assert forbidden not in text


def test_producers_receive_the_typed_startup_flag(monkeypatch):
    module = _module()
    startup_parameters = []

    def capture_node(**kwargs):
        startup_parameters.append(kwargs["parameters"][0]["activate_perception"])
        return LifecycleNode(**kwargs)

    monkeypatch.setattr(module, "LifecycleNode", capture_node)
    for value, expected in [("false", False), ("true", True)]:
        startup_parameters.clear()
        module.generate_launch_description()
        assert len(startup_parameters) == 2
        context = LaunchContext()
        context.launch_configurations["activate_perception"] = value
        assert all(parameter.evaluate(context) is expected for parameter in startup_parameters)
