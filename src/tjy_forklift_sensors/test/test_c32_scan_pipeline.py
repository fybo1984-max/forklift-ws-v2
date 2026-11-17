import copy
import importlib.util
import math
import os
from pathlib import Path
import sys

import yaml


sys.dont_write_bytecode = True


def _source_dir():
    configured = os.environ.get("TJY_SENSORS_SOURCE_DIR")
    return (
        Path(configured).resolve()
        if configured
        else Path(__file__).resolve().parents[1]
    )


def _workspace_root():
    configured = os.environ.get("TJY_WORKSPACE_ROOT")
    return (
        Path(configured).resolve()
        if configured
        else Path(__file__).resolve().parents[3]
    )


def _module():
    path = _source_dir() / "launch" / "c32_scan_pipeline.launch.py"
    spec = importlib.util.spec_from_file_location("c32_scan_pipeline", path)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _sensor_path():
    return _workspace_root() / "config" / "sensors.yaml"


def test_authoritative_projection_is_enabled_and_complete():
    module = _module()
    contract = module._load_c32_scan_contract(_sensor_path())
    assert contract["enabled"] is True
    assert contract["dds_transport"] == "udp"
    assert contract["raw_topic"] == "/point_cloud_raw"
    assert contract["filtered_topic"] == "/point_cloud_self_filtered"
    assert contract["scan_input_topic"] == "/point_cloud_scan_filtered"
    assert contract["scan_topic"] == "/scan"
    assert contract["scan_frame"] == "c32_ground_scan"
    assert contract["transform_tolerance_s"] == 0.05
    assert contract["scan_time_s"] == 0.10
    assert contract["queue_size"] == 1


def test_upstream_mapping_has_no_hidden_field_parameters():
    module = _module()
    contract = module._load_c32_scan_contract(_sensor_path())
    parameters = module._upstream_parameters(contract)
    assert parameters == {
        "target_frame": "c32_ground_scan",
        "transform_tolerance": 0.05,
        "queue_size": 1,
        "min_height": 0.10,
        "max_height": 2.10,
        "angle_min": -3.141592653589793,
        "angle_max": 3.141592653589793,
        "angle_increment": 0.003490658503988659,
        "scan_time": 0.10,
        "range_min": 0.15,
        "range_max": 30.0,
        "use_inf": True,
        "inf_epsilon": 1.0,
    }


def test_c32_clearing_ray_spacing_fits_navigation_grid():
    contract = _module()._load_c32_scan_contract(_sensor_path())
    mission = yaml.safe_load((_workspace_root() / "config/mission.yaml").read_text())
    metadata = yaml.safe_load(
        (_workspace_root() / mission["maps"]["navigation_yaml"]).read_text())
    # At the clearing limit, adjacent no-return beams must not leave a gap
    # wider than a map cell. The 0.5 degree projection left removed returns
    # between rays in the fixed-pose native obstacle replay.
    clearing_range = mission["navigation"]["nav2"]["raytrace_max_range_m"]
    gap = 2.0 * clearing_range * math.sin(contract["angle_increment_rad"] / 2.0)
    assert gap <= metadata["resolution"]


def test_invalid_or_incomplete_projection_fails_before_ros_graph(tmp_path):
    module = _module()
    baseline = yaml.safe_load(_sensor_path().read_text(encoding="utf-8"))
    cases = []
    missing = copy.deepcopy(baseline)
    del missing["c32"]["pointcloud_to_scan"]["scan_time_s"]
    cases.append(missing)
    invalid_angle = copy.deepcopy(baseline)
    invalid_angle["c32"]["pointcloud_to_scan"]["angle_increment_rad"] = 0.0
    cases.append(invalid_angle)
    aliased_topic = copy.deepcopy(baseline)
    aliased_topic["c32"]["filtered_pointcloud_topic"] = "/scan"
    cases.append(aliased_topic)
    invalid_bool = copy.deepcopy(baseline)
    invalid_bool["c32"]["pointcloud_to_scan"]["enabled"] = 1
    cases.append(invalid_bool)
    aliased_ground = copy.deepcopy(baseline)
    aliased_ground["c32"]["scan_ground_filter"]["output_topic"] = "/point_cloud_self_filtered"
    cases.append(aliased_ground)

    for index, candidate in enumerate(cases):
        path = tmp_path / f"invalid_{index}.yaml"
        path.write_text(yaml.safe_dump(candidate), encoding="utf-8")
        try:
            module._load_c32_scan_contract(path)
        except RuntimeError:
            pass
        else:
            raise AssertionError(f"invalid projection case {index} was accepted")


def test_disabling_ground_filter_restores_vehicle_only_scan_input(tmp_path):
    module = _module()
    config = yaml.safe_load(_sensor_path().read_text(encoding="utf-8"))
    config["c32"]["scan_ground_filter"]["enabled"] = False
    path = tmp_path / "without_ground.yaml"
    path.write_text(yaml.safe_dump(config), encoding="utf-8")
    assert module._load_c32_scan_contract(path)["scan_input_topic"] == "/point_cloud_self_filtered"


def test_launch_contains_no_driver_can_or_vehicle_output_path():
    text = (
        _source_dir() / "launch" / "c32_scan_pipeline.launch.py"
    ).read_text(encoding="utf-8")
    for forbidden in (
        "lslidar_driver_node",
        "SocketCAN",
        "can_steering",
        "can_drive_lift",
        "VehicleIntent",
        "forklift_can_owner",
    ):
        assert forbidden not in text
