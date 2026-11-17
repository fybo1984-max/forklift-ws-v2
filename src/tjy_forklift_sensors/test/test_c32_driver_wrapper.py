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
    path = SOURCE_DIR / "launch" / "c32_driver.launch.py"
    spec = importlib.util.spec_from_file_location("c32_driver", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _write_candidate(tmp_path, mutate):
    candidate = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    mutate(candidate)
    path = tmp_path / "sensors.yaml"
    path.write_text(yaml.safe_dump(candidate), encoding="utf-8")
    return path


def test_attended_contract_is_enabled_and_maps_every_official_cx_parameter():
    module = _module()
    contract = module._load_c32_driver_contract(SENSOR_PATH)
    assert contract["enabled"] is True
    assert contract["dds_transport"] == "udp"
    assert contract["lidar_type"] == "CX"
    assert contract["device_ip"] == "192.168.0.100"
    assert contract["use_first_point_time"] is True
    assert contract["use_absolute_time"] is False
    assert contract["pcl_type"] is False
    assert contract["publish_scan"] is False

    parameters = module._driver_parameters(contract)
    assert set(parameters) == {
        "lidar_type",
        "pcap",
        "packet_rate",
        "frame_id",
        "add_multicast",
        "group_ip",
        "use_time_service",
        "device_ip",
        "msop_port",
        "difop_port",
        "pointcloud_topic",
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
    }
    assert parameters["pointcloud_topic"] == "/point_cloud_raw"
    assert "raw_pointcloud_topic" not in parameters
    assert "transform_main" not in parameters
    assert "transform_imu" not in parameters


@pytest.mark.parametrize(
    "mutation, message",
    [
        (
            lambda root: root["c32"]["driver_runtime"].update({"pcap": "/tmp/a.pcap"}),
            "live CX",
        ),
        (
            lambda root: root["c32"]["driver_runtime"].update(
                {"use_first_point_time": False}
            ),
            "point timing",
        ),
        (
            lambda root: root["c32"]["driver_runtime"].update({"pcl_type": True}),
            "output type",
        ),
        (
            lambda root: root["c32"]["driver_runtime"].update({"publish_scan": True}),
            "LaserScan ownership",
        ),
        (
            lambda root: root["c32"]["driver_runtime"].update({"yaw": 1.57}),
            "static TF",
        ),
        (
            lambda root: root["c32"]["driver_runtime"].update(
                {"filter_angle_file": "mask.csv"}
            ),
            "angle-filter mode",
        ),
        (
            lambda root: root["c32"]["driver_runtime"].update(
                {"add_multicast": True}
            ),
            "multicast mode",
        ),
        (
            lambda root: root["c32"].update({"msop_port": 70000}),
            "1..65535",
        ),
        (
            lambda root: root["c32"]["driver_runtime"].update({"unexpected": 1}),
            "keys mismatch",
        ),
    ],
)
def test_incompatible_driver_contract_is_rejected_before_launch(
    tmp_path, mutation, message
):
    module = _module()
    with pytest.raises(RuntimeError, match=message):
        module._load_c32_driver_contract(_write_candidate(tmp_path, mutation))


def test_valid_field_values_come_from_yaml_without_source_mirror(tmp_path):
    module = _module()

    def mutate(root):
        root["c32"].update(
            {
                "device_ip": "192.168.0.101",
                "msop_port": 2468,
                "difop_port": 2469,
                "frame_id": "reviewed_c32_link",
                "raw_pointcloud_topic": "/reviewed/c32/raw",
            }
        )
        root["c32"]["driver_runtime"].update(
            {
                "packet_rate": 1700.0,
                "min_range": 0.20,
                "max_range": 180.0,
                "horizontal_angle_resolution": 0.20,
            }
        )

    contract = module._load_c32_driver_contract(_write_candidate(tmp_path, mutate))
    assert contract["device_ip"] == "192.168.0.101"
    assert contract["msop_port"] == 2468
    assert contract["frame_id"] == "reviewed_c32_link"
    assert contract["raw_pointcloud_topic"] == "/reviewed/c32/raw"
    assert contract["packet_rate"] == 1700.0


def test_disabled_launch_does_not_resolve_vendor_or_create_node(monkeypatch, tmp_path):
    module = _module()
    share = tmp_path / "share"
    config = share / "config"
    config.mkdir(parents=True)
    candidate = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    candidate["c32"]["driver_runtime"]["enabled"] = False
    (config / "sensors.yaml").write_text(
        yaml.safe_dump(candidate), encoding="utf-8"
    )
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(share))
    monkeypatch.setattr(
        module,
        "_resolve_admitted_dependencies",
        lambda: (_ for _ in ()).throw(AssertionError("dependency lookup occurred")),
    )
    description = module.generate_launch_description()
    assert not any(isinstance(entity, Node) for entity in description.entities)


def test_enabled_launch_can_create_node_with_disabled_empty_matrices(monkeypatch, tmp_path):
    module = _module()
    share = tmp_path / "share"
    config = share / "config"
    config.mkdir(parents=True)
    candidate = yaml.safe_load(SENSOR_PATH.read_text(encoding="utf-8"))
    candidate["c32"]["driver_runtime"]["enabled"] = True
    (config / "sensors.yaml").write_text(
        yaml.safe_dump(candidate), encoding="utf-8"
    )
    monkeypatch.setattr(module, "get_package_share_directory", lambda _: str(share))
    monkeypatch.setattr(module, "_resolve_admitted_dependencies", lambda: None)

    description = module.generate_launch_description()
    assert sum(isinstance(entity, Node) for entity in description.entities) == 1


def test_dependency_gate_rejects_legacy_and_checks_pinned_version(tmp_path):
    module = _module()
    legacy = "/home/jetson/Lslidar_ROS2/install_tao"
    with pytest.raises(RuntimeError, match="prohibited legacy"):
        module._validate_dependency_prefixes(
            {"lslidar_driver": legacy, "lslidar_msgs": legacy}
        )

    admitted = tmp_path / "dependencies" / "install"
    for package in ("lslidar_driver", "lslidar_msgs"):
        package_share = admitted / "share" / package
        package_share.mkdir(parents=True)
        (package_share / "package.xml").write_text(
            f"<package><version>{module._PINNED_VENDOR_VERSION}</version></package>",
            encoding="utf-8",
        )
    checked = module._validate_dependency_prefixes(
        {"lslidar_driver": str(admitted), "lslidar_msgs": str(admitted)},
        admitted_prefixes=(admitted,),
    )
    assert checked["lslidar_driver"] == admitted.resolve()


def test_wrapper_does_not_invoke_vendor_maintenance_services():
    text = (SOURCE_DIR / "launch" / "c32_driver.launch.py").read_text(
        encoding="utf-8"
    )
    for service in (
        "network_setup",
        "motor_speed",
        "motor_control",
        "power_control",
        "time_mode",
    ):
        assert service not in text
