import importlib.util
import math
import os
from pathlib import Path
import sys

from launch import LaunchContext
import pytest


sys.dont_write_bytecode = True


def _source_root() -> Path:
    return Path(os.environ["TJY_LOCALIZATION_SOURCE_DIR"]).resolve()


def _load_launch_module():
    launch_file = _source_root() / "launch" / "frozen_map_localization.launch.py"
    spec = importlib.util.spec_from_file_location("frozen_map_localization", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _contract(module):
    workspace = Path(os.environ["TJY_WORKSPACE_ROOT"]).resolve()
    contract = module._resolve_runtime_contract(
        str(workspace / "config" / "mission.yaml"),
        str(workspace / "config" / "sensors.yaml"),
        str(workspace / "config" / "vehicle.yaml"),
    )
    return workspace, contract


def test_launch_resolves_hash_and_three_yaml_contract():
    module = _load_launch_module()
    workspace, contract = _contract(module)
    assert contract["frozen_state"] == (
        workspace / "maps" / "active" / "site_mapping_2d_20260902_174638.pbstream"
    ).resolve()
    assert contract["scan_topic"] == "/scan"
    assert contract["imu_topic"] == "/imu/h30_conditioned"
    assert contract["tracked_pose_topic"] == "/tracked_pose"
    assert contract["tracked_pose_timeout_s"] == 0.75
    assert contract["min_z_m"] == -1.60
    assert contract["max_z_m"] == 2.0
    assert contract["use_pose_extrapolator"] is False
    assert contract["publish_tracked_pose"] is True
    assert contract["station_4_pose"] == (
        0.340592106, 11.704571779, -1.618709513
    )
    assert contract["base_to_tracking_xyz_m"] == [0.800911, 0.0, 1.42]
    assert contract["base_to_tracking_yaw_rad"] == math.pi


def test_station4_seed_is_composed_into_cartographer_tracking_frame():
    module = _load_launch_module()
    _, contract = _contract(module)
    context = LaunchContext()
    context.launch_configurations.update({
        "initial_pose_source": "station_4",
        "initial_pose_x": "",
        "initial_pose_y": "",
        "initial_pose_yaw": "",
    })
    seed = module._resolve_initial_tracking_pose(context, contract)
    base_x, base_y, base_yaw = contract["station_4_pose"]
    offset_x, offset_y, _ = contract["base_to_tracking_xyz_m"]
    assert seed["source"] == "station_4"
    assert seed["tracking_x_m"] == pytest.approx(
        base_x + math.cos(base_yaw) * offset_x - math.sin(base_yaw) * offset_y
    )
    assert seed["tracking_y_m"] == pytest.approx(
        base_y + math.sin(base_yaw) * offset_x + math.cos(base_yaw) * offset_y
    )
    assert seed["tracking_z_m"] == 0.0
    assert seed["tracking_yaw_rad"] == pytest.approx(
        math.atan2(
            math.sin(base_yaw + math.pi),
            math.cos(base_yaw + math.pi),
        )
    )


def test_explicit_seed_supports_starting_away_from_station4_and_rejects_partial_pose():
    module = _load_launch_module()
    _, contract = _contract(module)
    context = LaunchContext()
    context.launch_configurations.update({
        "initial_pose_source": "explicit",
        "initial_pose_x": "1.25",
        "initial_pose_y": "-2.5",
        "initial_pose_yaw": "0.75",
    })
    seed = module._resolve_initial_tracking_pose(context, contract)
    assert seed["base_x_m"] == 1.25
    assert seed["base_y_m"] == -2.5
    assert seed["base_yaw_rad"] == 0.75

    context.launch_configurations["initial_pose_yaw"] = ""
    with pytest.raises(RuntimeError, match="requires x, y and yaw"):
        module._resolve_initial_tracking_pose(context, contract)


def test_template_is_fully_generated_from_authoritative_values():
    module = _load_launch_module()
    _, contract = _contract(module)
    template = (
        _source_root() / "config" / "forklift_2d_frozen_localization.lua.in"
    ).read_text(encoding="utf-8")
    rendered = module._render_cartographer_configuration(template, contract)
    assert "@" not in rendered
    assert 'map_frame = "map"' in rendered
    assert 'tracking_frame = "imu_link"' in rendered
    assert 'published_frame = "base_footprint"' in rendered
    assert "publish_tracked_pose = true" in rendered
    assert "use_pose_extrapolator = false" in rendered
    assert "TRAJECTORY_BUILDER_2D.min_z = -1.6000000000000001" in rendered
    assert "POSE_GRAPH.optimize_every_n_nodes = 5" in rendered
    assert "POSE_GRAPH.global_sampling_ratio = 0\n" in rendered
    assert "TRAJECTORY_BUILDER_2D.max_range = 8\n" in rendered
    assert contract["constraint_search_window_m"] == pytest.approx(0.23)
    assert contract["constraint_search_window_rad"] == pytest.approx(math.radians(10))
    assert "POSE_GRAPH.global_constraint_search_after_n_seconds = 1000000000" in rendered
    assert "fast_correlative_scan_matcher.linear_search_window = 0.23000000000000001" in rendered


def test_template_rejects_missing_or_duplicate_tokens():
    module = _load_launch_module()
    _, contract = _contract(module)
    template = (
        _source_root() / "config" / "forklift_2d_frozen_localization.lua.in"
    ).read_text(encoding="utf-8")
    try:
        module._render_cartographer_configuration(
            template.replace("@MIN_Z_M@", "-1.6"), contract
        )
    except RuntimeError:
        pass
    else:
        raise AssertionError("template with missing authority token was accepted")

    try:
        module._render_cartographer_configuration(
            template + "\n-- @MIN_Z_M@\n", contract
        )
    except RuntimeError:
        pass
    else:
        raise AssertionError("duplicate authority token was accepted")


def test_launch_is_disabled_by_default_and_has_no_field_overrides():
    module = _load_launch_module()
    description = module.generate_launch_description()
    start_argument = next(
        entity
        for entity in description.entities
        if getattr(entity, "name", None) == "start_localization"
    )
    assert start_argument.default_value[0].text == "false"
    autostart_argument = next(
        entity
        for entity in description.entities
        if getattr(entity, "name", None) == "autostart_quality"
    )
    assert autostart_argument.default_value[0].text == "false"
    orchestration_argument = next(
        entity
        for entity in description.entities
        if getattr(entity, "name", None) == "orchestrate_children"
    )
    assert orchestration_argument.default_value[0].text == "false"
    argument_names = {
        getattr(entity, "name", None) for entity in description.entities
    }
    assert "mission_config" not in argument_names
    assert "sensor_config" not in argument_names
    assert "vehicle_config" not in argument_names
    assert "initial_pose_source" in argument_names
    assert "initial_pose_x" in argument_names
    assert "initial_pose_y" in argument_names
    assert "initial_pose_yaw" in argument_names
    assert module._enabled("true") is True
    assert module._enabled("false") is False
    launch_text = (
        _source_root() / "launch" / "frozen_map_localization.launch.py"
    ).read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument("scan_topic"' not in launch_text
    assert 'DeclareLaunchArgument("imu_topic"' not in launch_text
    assert 'DeclareLaunchArgument("min_z"' not in launch_text
    assert 'LaunchConfiguration("mission_config")' not in launch_text
    assert 'LaunchConfiguration("sensor_config")' not in launch_text
    assert 'LaunchConfiguration("vehicle_config")' not in launch_text
    assert 'get_package_share_directory("tjy_forklift_config")' in launch_text
    assert 'executable="forklift_localization_runtime_node"' in launch_text
    assert 'name="forklift_localization_runtime"' in launch_text
    assert "if autostart_quality:" in launch_text
    assert 'goal_state="inactive"' in launch_text
    assert "localization_quality_lifecycle_manager" not in launch_text
    assert "target_lifecycle_node=runtime" in launch_text
    assert '"-start_trajectory_with_default_topics=false"' in launch_text
    assert '"trajectory_start_service": "/start_trajectory"' in launch_text


def test_quality_runtime_consumes_real_cartographer_pose_without_fake_covariance():
    source = (_source_root() / "src" / "localization_quality_lifecycle_node.cpp").read_text(
        encoding="utf-8"
    )
    header = (
        _source_root()
        / "include"
        / "tjy_forklift_localization"
        / "localization_quality_lifecycle_node.hpp"
    ).read_text(encoding="utf-8")
    assert "PoseStamped" in source
    assert "PoseWithCovarianceStamped" not in source
    assert "PoseWithCovarianceStamped" not in header
    assert "diagnostics_subscription" not in source
