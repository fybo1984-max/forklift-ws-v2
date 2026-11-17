"""Offline configuration transactions, including rejected and fast profiles."""
import importlib.util
import math
from pathlib import Path
import subprocess

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("speed_config", ROOT / "tools/speed_config.py")
speed = importlib.util.module_from_spec(spec)
spec.loader.exec_module(speed)


def vehicle():
    return (ROOT / "config/vehicle.yaml").read_text()


@pytest.mark.parametrize("nav,dock", [(1.0, 0.3), (0.3, 0.1), (0.3, 0.3)])
def test_profiles_pass_production_parser_and_cover_encoded_speed(tmp_path, nav, dock):
    original = vehicle()
    motion = yaml.safe_load(original)["motion"]
    values = speed.speed_values(motion, nav, dock)
    path = tmp_path / "vehicle.yaml"
    path.write_text(original)
    inspector = ROOT / "install/tjy_forklift_config/lib/tjy_forklift_config/tjy_runtime_config_inspect"
    speed.validated_write(path, original, speed.replace_motion_values(original, values),
                          inspector, ROOT / "config/mission.yaml")
    result = yaml.safe_load(path.read_text())
    changed = result.pop("motion")
    unchanged = yaml.safe_load(original)
    unchanged.pop("motion")
    assert result == unchanged
    assert changed["pickup_outside_speed_max_mps"] == dock
    assert changed["max_steered_wheel_speed_mps"] >= nav
    encoded_speed = math.floor(nav / motion["traction_feedback_speed_per_rpm_mps"] + 0.5) * motion["traction_feedback_speed_per_rpm_mps"]
    assert encoded_speed <= changed["max_steered_wheel_speed_mps"]
    assert changed["max_traction_demand"] * motion["traction_feedback_speed_per_rpm_mps"] >= nav
    assert changed["precision_speed_min_mps"] == motion["precision_speed_min_mps"]


@pytest.mark.parametrize("nav,dock", [(float("nan"), .1), (1, float("inf")),
                                      (-1, .1), (.1, .3), (1, .001), (100, .1)])
def test_invalid_values_never_produce_a_profile(nav, dock):
    with pytest.raises(ValueError):
        speed.speed_values(yaml.safe_load(vehicle())["motion"], nav, dock)


def test_validation_failure_leaves_original_bytes(tmp_path):
    original = vehicle()
    path = tmp_path / "vehicle.yaml"
    path.write_text(original)
    with pytest.raises(subprocess.CalledProcessError):
        speed.validated_write(path, original, "not valid", Path("/usr/bin/false"),
                              ROOT / "config/mission.yaml")
    assert path.read_text() == original
    assert list(tmp_path.iterdir()) == [path]


def test_navigation_and_withdrawal_tune_independently():
    motion = yaml.safe_load(vehicle())["motion"]
    values = speed.speed_values(motion, navigation=0.4, withdrawal=0.15, retreat=0.15)
    assert values["cruise_speed_mps"] == 0.4
    assert values["withdrawal_speed_max_mps"] == 0.15
    assert values["retreat_speed_max_mps"] == 0.15
    assert values["precision_speed_max_mps"] == motion["precision_speed_max_mps"]
    assert values["pickup_outside_speed_max_mps"] == motion["pickup_outside_speed_max_mps"]
    assert values["max_traction_demand"] * motion["traction_feedback_speed_per_rpm_mps"] >= 0.4
    with pytest.raises(ValueError):
        speed.speed_values(motion, navigation=0.1, withdrawal=0.15)


def test_insertion_speed_is_independent_and_inside_the_vehicle_envelope():
    motion = yaml.safe_load(vehicle())["motion"]
    values = speed.speed_values(motion, insertion=0.06)
    assert values["insertion_speed_max_mps"] == 0.06
    assert values["precision_speed_max_mps"] == motion["precision_speed_max_mps"]
    assert values["withdrawal_speed_max_mps"] == motion["withdrawal_speed_max_mps"]
    assert values["retreat_speed_max_mps"] == motion["retreat_speed_max_mps"]
    assert values["max_steered_wheel_speed_mps"] >= values["insertion_speed_max_mps"]
    with pytest.raises(ValueError):
        speed.speed_values(motion, insertion=0.41)
    with pytest.raises(ValueError):
        speed.speed_values(motion, insertion=0.01)


def test_concurrent_speed_updates_cannot_overwrite_a_newer_profile(tmp_path, monkeypatch):
    from concurrent.futures import ThreadPoolExecutor
    from threading import Event

    path = tmp_path / "vehicle.yaml"
    original = "original\n"
    path.write_text(original)
    before_commit = Event()
    release_commit = Event()
    second_done = Event()
    real_replace = speed.os.replace

    def paused_replace(source, target):
        if Path(source).read_text() == "first\n":
            before_commit.set()
            assert release_commit.wait(3)
        real_replace(source, target)

    def second_update():
        try:
            speed.validated_write(path, original, "second\n", Path("/unused"), Path("/unused"))
        finally:
            second_done.set()

    monkeypatch.setattr(speed.os, "replace", paused_replace)
    monkeypatch.setattr(speed.subprocess, "run", lambda *args, **kwargs: None)
    with ThreadPoolExecutor(max_workers=2) as pool:
        first = pool.submit(speed.validated_write, path, original, "first\n",
                            Path("/unused"), Path("/unused"))
        try:
            assert before_commit.wait(2)
            second = pool.submit(second_update)
            second_done.wait(0.5)
        finally:
            release_commit.set()
        first.result(timeout=2)
        with pytest.raises(ValueError, match="配置已被其他编辑修改"):
            second.result(timeout=2)
    assert path.read_text() == "first\n"
    assert list(tmp_path.iterdir()) == [path]


@pytest.mark.parametrize("field,value", [("precision_speed_min_mps", 0.01),
                                        ("docking_pivot_yaw_rate_rad_s", 0.01)])
def test_offline_check_rejects_unencodable_minimums(monkeypatch, field, value):
    module_spec = importlib.util.spec_from_file_location("offline_checker", ROOT / "tools/config_check.py")
    checker = importlib.util.module_from_spec(module_spec)
    module_spec.loader.exec_module(checker)
    original_load = checker.load_yaml
    modified_vehicle = yaml.safe_load(vehicle())
    modified_vehicle["motion"][field] = value
    monkeypatch.setattr(checker, "load_yaml", lambda name:
                        modified_vehicle if name == "config/vehicle.yaml" else original_load(name))
    with pytest.raises(ValueError, match="minimum encodable"):
        checker.main()
