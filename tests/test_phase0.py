from hashlib import sha256
import math
from pathlib import Path
import subprocess
import runpy

import yaml
import pytest


ROOT = Path(__file__).resolve().parents[1]


def read_yaml(relative):
    return yaml.safe_load((ROOT / relative).read_text(encoding="utf-8"))


def test_offline_check_passes_without_ros_environment():
    result = subprocess.run(
        [str(ROOT / "forklift"), "check"],
        cwd=ROOT,
        text=True,
        capture_output=True,
        check=False,
        env={"PATH": "/usr/local/bin:/usr/bin:/bin"},
    )
    assert result.returncode == 0, result.stderr
    assert "no ROS, CAN, network socket, or vehicle output" in result.stdout


def test_search_grid_must_meet_real_station_arrival_tolerance():
    check = runpy.run_path(str(ROOT / "tools/config_check.py"))["check_nav2_resolution"]
    mission = read_yaml("config/mission.yaml")
    metadata = read_yaml(mission["maps"]["navigation_yaml"])
    check(mission, metadata)
    mission["navigation"]["nav2"]["planner_downsampling_factor"] = 2
    with pytest.raises(ValueError, match="endpoint error"):
        check(mission, metadata)


def test_global_costmap_receipt_lease_is_configurable_and_validated(monkeypatch):
    main = runpy.run_path(str(ROOT / "tools/config_check.py"))["main"]
    original_loader = main.__globals__["load_yaml"]
    mission = read_yaml("config/mission.yaml")
    monkeypatch.setitem(main.__globals__, "load_yaml", lambda relative:
                        mission if relative == "config/mission.yaml" else original_loader(relative))
    for lease in (1.5, 12.0):
        mission["navigation"]["keepout"]["global_costmap_timeout_s"] = lease
        main()
    for lease in (0, -1.0, float("nan"), float("inf"), True):
        mission["navigation"]["keepout"]["global_costmap_timeout_s"] = lease
        with pytest.raises(ValueError, match="positive finite seconds"):
            main()


def test_operator_configuration_surface_is_exactly_three_yaml_files():
    assert {path.name for path in (ROOT / "config").glob("*.yaml")} == {
        "vehicle.yaml", "sensors.yaml", "mission.yaml"
    }


def test_active_map_assets_match_manifest():
    manifest = read_yaml("maps/active/manifest.yaml")
    for key in ("localization_state", "navigation_yaml", "navigation_image"):
        entry = manifest[key]
        payload = (ROOT / "maps/active" / entry["file"]).read_bytes()
        assert sha256(payload).hexdigest() == entry["sha256"]


def test_old_ackermann_runtime_and_legacy_network_are_not_active():
    active_text = "\n".join(
        (ROOT / "config" / name).read_text(encoding="utf-8")
        for name in ("vehicle.yaml", "sensors.yaml", "mission.yaml")
    )
    assert "senior_akm" not in active_text
    assert "192.168.1." not in active_text
    assert "turn_on_wheeltec_robot" not in active_text
    vehicle = read_yaml("config/vehicle.yaml")
    assert vehicle["motion"]["model"] == "single_steered_driven_wheel"
    expected_speed_per_rpm = 0.3 / 27.84 * 2.0 * 3.1415 / 60.0 * 0.115
    assert math.isclose(
        vehicle["motion"]["traction_feedback_speed_per_rpm_mps"],
        expected_speed_per_rpm,
        rel_tol=0.0,
        abs_tol=1e-18,
    )
    assert vehicle["steering_feedback"]["raw_zero"] == 55442
    assert vehicle["steering_feedback"]["raw_counts_per_degree"] == 41455.77777
    assert vehicle["steering_feedback"]["raw_right_90deg"] == -3675578
    assert vehicle["steering_feedback"]["raw_left_90deg"] == 3786462
    assert vehicle["fork"]["feedback"] == {
        "reference_encoder_raw": 19982,
        "reference_height_m": 0.096,
        "meters_per_count": 0.255 / 4571,
    }


def test_live_commands_without_required_inputs_do_not_start():
    # Production now exists; missing envelope/recording must still fail before
    # launching nodes. The unimplemented 3D path remains explicitly locked.
    for command, reason in (("run", "--envelope"), ("map-2d", "--bag"),
                            ("map-3d-replay", "safety-locked")):
        result = subprocess.run(
            [str(ROOT / "forklift"), command],
            cwd=ROOT,
            text=True,
            capture_output=True,
            check=False,
        )
        assert result.returncode == 2
        assert reason in result.stderr


def test_pure_hardware_algorithms_have_no_device_io_entry_point():
    source_root = ROOT / "src" / "tjy_forklift_hardware"
    # SocketCAN/ROS adapters are admitted now. The pure conversion/scheduling
    # boundary must remain independent; banning I/O in the whole driver would
    # incorrectly require deleting the production implementation.
    pure_modules = (
        "protocol", "command_encoder", "command_arbiter", "feedback_router",
        "fork_height_controller", "drive_lift_group_scheduler",
        "steering_target_scheduler", "parking_scheduler",
    )
    implementation = "\n".join(
        (source_root / folder / f"{name}.{extension}").read_text(encoding="utf-8")
        for name in pure_modules
        for folder, extension in (("src", "cpp"), ("include/tjy_forklift_hardware", "hpp"))
    )
    for prohibited in (
        "sys/socket.h",
        "linux/can.h",
        "linux/can/raw.h",
        "AF_CAN",
        "PF_CAN",
        "socket(",
        "bind(",
        "recv(",
        "send(",
        "sendto(",
        "sendmsg(",
        "rclcpp",
        "rclpy",
    ):
        assert prohibited not in implementation


def test_build_entry_discards_inherited_ros_overlays():
    build_script = (ROOT / "forklift").read_text(encoding="utf-8")
    unset_variables = {
        variable
        for line in build_script.splitlines()
        if line.strip().startswith("unset ")
        for variable in line.strip().split()[1:]
    }
    assert {
        "AMENT_PREFIX_PATH",
        "CMAKE_PREFIX_PATH",
        "COLCON_PREFIX_PATH",
        "ROS_PACKAGE_PATH",
        "PYTHONPATH",
        "LD_LIBRARY_PATH",
    } <= unset_variables
    assert "source /opt/ros/humble/setup.bash" in build_script


def test_offline_can_role_verifier_has_no_live_interface_commands():
    build_script = (ROOT / "forklift").read_text(encoding="utf-8")
    command_block = build_script.split("verify-can-roles)", 1)[1].split(";;", 1)[0]
    for prohibited in ("ip link", "candump", "cansend", "ros2", "/sys/class/net"):
        assert prohibited not in command_block
    assert "tjy_can_role_verify" in command_block
