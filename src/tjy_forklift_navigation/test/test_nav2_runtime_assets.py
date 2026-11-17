import importlib.util
import math
import os
from pathlib import Path
import shutil
import sys
import xml.etree.ElementTree as ET

import yaml
import pytest


sys.dont_write_bytecode = True


def _source_root() -> Path:
    return Path(os.environ["TJY_NAVIGATION_SOURCE_DIR"]).resolve()


def _workspace_root() -> Path:
    return Path(os.environ["TJY_WORKSPACE_ROOT"]).resolve()


def _load_module():
    launch_file = _source_root() / "launch" / "navigation_runtime.launch.py"
    spec = importlib.util.spec_from_file_location("navigation_runtime", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _contract(module, root=None):
    root = root or _workspace_root()
    return module._resolve_runtime_contract(
        str(root / "config" / "mission.yaml"),
        str(root / "config" / "sensors.yaml"),
        str(root / "config" / "vehicle.yaml"),
    )


def _render(module):
    contract = _contract(module)
    template = (
        _source_root() / "behavior_trees" / "navigate_to_pose_wait_replan.xml.in"
    ).read_text(encoding="utf-8")
    bt = module._render_behavior_tree(template, contract)
    return contract, bt, module._render_nav2_parameters(
        contract, Path("/tmp/offline-nav2-test.xml"), False
    )


def test_flattened_scan_uses_actual_tracking_plane_height():
    module = _load_module()
    contract, _, parameters = _render(module)
    sensors = yaml.safe_load((_workspace_root() / "config/sensors.yaml").read_text())
    minimum = -sensors["h30_imu"]["base_xyz_m"][2]
    assert contract["projected_scan_min_height_m"] == minimum
    for name in ("local_costmap", "global_costmap"):
        layer = parameters[name][name]["ros__parameters"]["obstacle_layer"]
        assert layer["min_obstacle_height"] == minimum
        assert layer["c32_scan"]["min_obstacle_height"] == minimum


def test_authoritative_contract_resolves_map_and_c32_only():
    module = _load_module()
    contract = _contract(module)
    assert contract["map_yaml"].name.endswith("20260904.yaml")
    assert contract["map_topic"] == "/map"
    assert contract["scan_topic"] == "/scan"
    assert contract["scan_topic"] not in contract["olei_topics"]
    assert contract["raw_cmd_vel_topic"] == "/forklift/navigation/cmd_vel_raw"
    assert contract["cmd_vel_topic"] == "/forklift/navigation/cmd_vel"
    assert contract["turning_radius_m"] == 0.875911
    assert contract["keepout_global_costmap_topic"] == "/global_costmap/costmap_raw"


def test_keepout_transport_profile_uses_native_udp_without_shared_memory():
    namespace = {"dds": "http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles"}
    profile = ET.parse(_workspace_root() / "config" / "control_udp_transport.xml").getroot()
    assert profile.find("dds:transport_descriptors/dds:transport_descriptor/dds:type",
                        namespace).text == "UDPv4"
    participant = profile.find("dds:participant", namespace)
    assert participant.attrib["is_default_profile"] == "true"
    assert participant.find("dds:rtps/dds:useBuiltinTransports", namespace).text == "false"


def test_rendered_parameters_use_only_admitted_upstream_plugins():
    module = _load_module()
    contract, _, params = _render(module)
    planner = params["planner_server"]["ros__parameters"]["GridBased"]
    controller = params["controller_server"]["ros__parameters"]["FollowPath"]
    assert planner["plugin"] == "nav2_smac_planner/SmacPlannerHybrid"
    assert planner["downsample_costmap"] is False
    assert planner["downsampling_factor"] == 1
    assert planner["motion_model_for_search"] == "REEDS_SHEPP"
    assert planner["minimum_turning_radius"] == contract["turning_radius_m"]
    # 站间路径允许Reeds-Shepp生成受控倒车段；托盘附近插退叉仍由Docking独立执行。
    assert planner["reverse_penalty"] == 1.0
    assert contract["reverse_penalty"] == 1.0
    assert controller["plugin"] == (
        "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController"
    )
    assert controller["allow_reversing"] is True
    assert controller["use_rotate_to_heading"] is False
    assert params["map_server"]["ros__parameters"]["topic_name"] == contract["map_topic"]
    assert (
        params["global_costmap"]["global_costmap"]["ros__parameters"]
        ["static_layer"]["map_topic"]
        == contract["map_topic"]
    )
    assert params["behavior_server"]["ros__parameters"]["behavior_plugins"] == ["wait"]
    goal_checkers = params["controller_server"]["ros__parameters"]
    assert goal_checkers["goal_checker_plugins"] == [
        "goal_checker", "docking_alignment_goal_checker", "parking_handoff_goal_checker"
    ]
    assert goal_checkers["goal_checker"]["xy_goal_tolerance"] == 0.03
    assert (
        goal_checkers["docking_alignment_goal_checker"]["xy_goal_tolerance"]
        == 0.03
    )
    assert goal_checkers["docking_alignment_goal_checker"]["plugin"] == (
        "nav2_controller::SimpleGoalChecker"
    )
    assert goal_checkers["parking_handoff_goal_checker"]["xy_goal_tolerance"] == 0.30
    rendered = yaml.safe_dump(params)
    for forbidden in (
        "nav2_behaviors/Spin", "nav2_behaviors/BackUp",
        "nav2_behaviors/DriveOnHeading", "use_ackermann_constraints",
        "use_interpolation", "wheeltec", "senior_akm",
    ):
        assert forbidden not in rendered


def test_both_costmaps_observe_only_c32_and_use_loaded_footprint():
    module = _load_module()
    contract, _, params = _render(module)
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    global_costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    for costmap in (local, global_costmap):
        obstacle = costmap["obstacle_layer"]
        assert obstacle["observation_sources"] == "c32_scan"
        assert obstacle["c32_scan"]["topic"] == contract["scan_topic"]
        assert costmap["footprint"] == module._footprint_parameter(
            contract["loaded_planning_footprint"]
        )
        assert costmap["filters"] == ["keepout_filter", "inflation_layer"]
        assert "inflation_layer" not in costmap["plugins"]
        assert costmap["inflation_layer"]["inflation_radius"] == 0.8
        assert obstacle["footprint_clearing_enabled"] is False
        assert obstacle["c32_scan"]["inf_is_valid"] is True
        text = yaml.safe_dump(costmap)
        for topic in contract["olei_topics"]:
            assert topic not in text


def test_controller_and_planner_share_static_walls_in_their_own_frames():
    module = _load_module()
    contract, _, params = _render(module)
    local = params["local_costmap"]["local_costmap"]["ros__parameters"]
    global_costmap = params["global_costmap"]["global_costmap"]["ros__parameters"]
    assert local["rolling_window"] is True
    assert local["global_frame"] == contract["odom_frame"]
    assert global_costmap["global_frame"] == contract["map_frame"]
    for costmap in (local, global_costmap):
        assert costmap["plugins"] == ["static_layer", "obstacle_layer"]
        assert costmap["static_layer"] == {
            "plugin": "nav2_costmap_2d::StaticLayer",
            "map_subscribe_transient_local": True,
            "map_topic": contract["map_topic"],
        }


def test_velocity_smoother_is_open_loop_and_keeps_reeds_shepp_reverse_motion():
    module = _load_module()
    contract, _, params = _render(module)
    smoother = params["velocity_smoother"]["ros__parameters"]
    assert smoother["feedback"] == "OPEN_LOOP"
    assert smoother["scale_velocities"] is True
    assert smoother["odom_topic"] == contract["odom_topic"]
    assert contract["raw_cmd_vel_topic"] != contract["cmd_vel_topic"]
    assert smoother["max_velocity"][0] == contract["cruise_speed_mps"]
    assert smoother["min_velocity"][0] == -contract["cruise_speed_mps"]
    assert smoother["max_accel"][0] == contract["smoother_max_acceleration_mps2"]
    assert smoother["max_decel"][0] == contract["smoother_max_deceleration_mps2"]


def test_lifecycle_order_includes_custom_boundaries_without_nav2_bond_wait():
    module = _load_module()
    _, _, params = _render(module)
    manager = params["lifecycle_manager"]["ros__parameters"]
    assert manager["bond_timeout"] == 0.0
    assert manager["node_names"] == [
        "forklift_navigation_control_odometry",
        "map_server",
        "forklift_keepout_mask",
        "costmap_filter_info_server",
        "planner_server",
        "controller_server",
        "behavior_server",
        "bt_navigator",
        "velocity_smoother",
        "forklift_navigation_intent",
    ]


def test_enabled_keepout_uses_official_filters_and_keeps_intent_last():
    module = _load_module()
    contract = _contract(module)
    contract["keepout_enabled"] = True
    params = module._render_nav2_parameters(
        contract, Path("/tmp/offline-nav2-test.xml"), False
    )
    for name in ("local_costmap", "global_costmap"):
        costmap = params[name][name]["ros__parameters"]
        assert costmap["filters"] == ["keepout_filter", "inflation_layer"]
        assert costmap["keepout_filter"] == {
            "plugin": "nav2_costmap_2d::KeepoutFilter",
            "enabled": True,
            "filter_info_topic": contract["keepout_filter_info_topic"],
        }
    info = params["costmap_filter_info_server"]["ros__parameters"]
    assert info["type"] == 0
    assert info["mask_topic"] == contract["keepout_mask_topic"]
    assert info["filter_info_topic"] == contract["keepout_filter_info_topic"]
    managed = params["lifecycle_manager"]["ros__parameters"]["node_names"]
    assert "forklift_keepout_mask" in managed
    assert "costmap_filter_info_server" in managed
    assert managed[-1] == "forklift_navigation_intent"


def test_tree_refreshes_obstacles_and_retries_same_goal_with_native_recovery():
    module = _load_module()
    contract, rendered, params = _render(module)
    root = ET.fromstring(rendered)
    tags = {element.tag for element in root.iter()}
    assert {"RetryUntilSuccessful", "PipelineSequence", "RateController",
            "ComputePathToPose", "FollowPath", "Wait"}.issubset(tags)
    assert root.find(".//RetryUntilSuccessful").attrib["num_attempts"] == "-1"
    assert root.find(".//ComputePathToPose").attrib["goal"] == "{goal}"
    arrival = root.find(".//ReactiveFallback")[0]
    assert arrival.tag == "GoalReached"
    assert arrival.attrib == {
        "goal": "{goal}", "global_frame": contract["map_frame"],
        "robot_base_frame": contract["base_frame"],
    }
    assert params["bt_navigator"]["ros__parameters"]["goal_reached_tol"] == \
        contract["navigation_handoff_xy_tolerance_m"]
    for forbidden in ("Spin", "BackUp", "DriveOnHeading"):
        assert forbidden not in tags
    clear = root.find(".//ClearEntireCostmap")
    assert clear.attrib["service_name"] == "/global_costmap/clear_entirely_global_costmap"
    assert "nav2_clear_costmap_service_bt_node" in module._BT_PLUGIN_LIBRARIES
    assert "@" not in rendered


@pytest.mark.parametrize("station", ["station_1", "station_2", "station_3"])
def test_original_waypoint_handoff_contains_planner_goal_cell(station):
    # Smac 1.1.20 returns an empty path when start and goal share its graph
    # node. The recorded 3.5 cm stop must already belong to the outside
    # waypoint handoff, before that no-displacement planning case is entered.
    module = _load_module()
    contract, _, parameters = _render(module)
    mission = yaml.safe_load((_workspace_root() / "config/mission.yaml").read_text())
    settings = mission["stations"][station]
    pose = settings.get("pivot_axis_pose", settings["pre_dock_pose"])
    origin = yaml.safe_load(contract["map_yaml"].read_text())["origin"]
    resolution = contract["map_resolution_m"] * contract["planner_downsampling_factor"]
    lower = [origin[i] + math.floor((pose[axis] - origin[i]) / resolution) * resolution
             for i, axis in enumerate(("x", "y"))]
    upper = [math.nextafter(value + resolution, value) for value in lower]
    tolerance = parameters["bt_navigator"]["ros__parameters"]["goal_reached_tol"]
    for x in (lower[0], upper[0]):
        for y in (lower[1], upper[1]):
            assert math.hypot(x - pose["x"], y - pose["y"]) <= tolerance
    assert parameters["controller_server"]["ros__parameters"]["goal_checker"][
        "xy_goal_tolerance"] == 0.03
    assert mission["acceptance"]["pickup"]["lateral_tolerance_m"] == 0.03


@pytest.mark.parametrize("tree_name", [
    "navigate_to_pose_wait_replan.xml.in",
    "navigate_to_docking_alignment_wait_replan.xml.in",
])
def test_both_production_trees_replan_from_measured_pose_at_configured_rate(tree_name):
    module = _load_module()
    contract = _contract(module)
    template = (_source_root() / "behavior_trees" / tree_name).read_text()
    root = ET.fromstring(module._render_behavior_tree(template, contract))
    rate = root.find(".//RateController")
    assert float(rate.attrib["hz"]) == contract["replan_frequency_hz"]
    assert [node.tag for node in rate] == ["ComputePathToPose"]
    assert rate[0].attrib["goal"] == "{goal}"
    assert root.find(".//IsPathValid") is None
    retry = root.find(".//Sequence[@name='WaitBeforeSameGoalRetry']")
    assert [node.tag for node in retry] == [
        "ClearEntireCostmap", "Wait", "ComputePathToPose", "AlwaysFailure"]
    assert retry[0].attrib["service_name"] == "/global_costmap/clear_entirely_global_costmap"
    assert retry[2].attrib["goal"] == "{goal}"
    for plugin in ("nav2_compute_path_to_pose_action_bt_node",
                   "nav2_follow_path_action_bt_node"):
        assert plugin in module._BT_PLUGIN_LIBRARIES


def test_parking_handoff_reuses_ordinary_tree_with_its_bounded_native_checker():
    module = _load_module()
    contract, ordinary, _ = _render(module)
    template = (_source_root() / "behavior_trees/navigate_to_pose_wait_replan.xml.in").read_text()
    parking = module._render_parking_handoff_tree(template, contract)
    assert parking.replace('goal_checker_id="parking_handoff_goal_checker"',
                           'goal_checker_id="goal_checker"') == ordinary
    assert contract["parking_handoff_bt_path"] != contract["docking_alignment_bt_path"]


def test_through_poses_tree_rejects_without_any_motion_node():
    module = _load_module()
    rendered = module._render_rejected_through_poses_tree()
    root = ET.fromstring(rendered)
    tags = [element.tag for element in root.iter()]
    assert tags == ["root", "BehaviorTree", "AlwaysFailure"]
    for forbidden in (
        "ComputePathToPose", "ComputePathThroughPoses", "FollowPath",
        "Wait", "Spin", "BackUp", "DriveOnHeading",
    ):
        assert forbidden not in rendered

    _, _, params = _render(module)
    navigator = params["bt_navigator"]["ros__parameters"]
    assert navigator["default_nav_to_pose_bt_xml"] != (
        navigator["default_nav_through_poses_bt_xml"]
    )
    assert navigator["default_nav_through_poses_bt_xml"].endswith(
        "/navigate_through_poses_rejected.xml"
    )


def test_fractional_local_costmap_size_is_rejected_not_rounded(tmp_path):
    module = _load_module()
    workspace = _workspace_root()
    shutil.copytree(workspace / "config", tmp_path / "config")
    shutil.copytree(workspace / "maps" / "active", tmp_path / "maps" / "active")
    mission_path = tmp_path / "config" / "mission.yaml"
    mission = yaml.safe_load(mission_path.read_text(encoding="utf-8"))
    mission["navigation"]["nav2"]["local_costmap_size_m"] = 6.5
    mission_path.write_text(yaml.safe_dump(mission), encoding="utf-8")

    try:
        _contract(module, tmp_path)
    except RuntimeError as error:
        assert "whole metres" in str(error)
    else:
        raise AssertionError("fractional costmap size was silently rounded")


def test_station_alignment_tree_uses_navigation_arrival_and_upstream_goal_checker():
    module = _load_module()
    contract = _contract(module)
    template = (
        _source_root() / "behavior_trees" /
        "navigate_to_docking_alignment_wait_replan.xml.in"
    ).read_text(encoding="utf-8")
    rendered = module._render_behavior_tree(template, contract)
    root = ET.fromstring(rendered)
    arrival = root.find(".//ReactiveFallback")[0]
    assert arrival.tag == "GoalReached"
    assert arrival.attrib["robot_base_frame"] == contract["base_frame"]
    follow = root.find(".//FollowPath")
    assert follow is not None
    assert follow.attrib["goal_checker_id"] == "docking_alignment_goal_checker"
    assert "@" not in rendered


def test_docking_alignment_runtime_path_rejects_parent_traversal():
    module = _load_module()
    root = _workspace_root()
    path = root / "runtime" / "temporary" / ".." / "alignment.xml"
    try:
        module._runtime_output_file(
            str(path), root,
            "mission.navigation.runtime.docking_alignment_behavior_tree_path",
        )
    except RuntimeError as error:
        assert "normalized absolute file path" in str(error)
    else:
        raise AssertionError("runtime path containing '..' was accepted")


def test_launch_defaults_are_double_locked_and_contain_no_can_owner():
    module = _load_module()
    # The source-tree config is a root-level deployment asset, while the
    # installed package places it below its own share directory.
    module.get_package_share_directory = lambda package: str(
        _workspace_root() if package == "tjy_forklift_config" else _source_root()
    )
    description = module.generate_launch_description()
    arguments = {
        entity.name: entity.default_value[0].text
        for entity in description.entities
        if getattr(entity, "name", None) in (
            "start_navigation", "autostart", "orchestrate_children"
        )
    }
    assert arguments == {
        "start_navigation": "false",
        "autostart": "false",
        "orchestrate_children": "false",
    }
    declared_names = {
        entity.name
        for entity in description.entities
        if getattr(entity, "name", None) is not None
    }
    assert not {
        "mission_config", "sensor_config", "vehicle_config"
    }.intersection(declared_names)
    launch_text = (
        _source_root() / "launch" / "navigation_runtime.launch.py"
    ).read_text(encoding="utf-8")
    for forbidden in (
        "tjy_forklift_hardware", "forklift_can_owner", "SocketCAN",
        "vehicle_intent_topic", "can_drive_lift", "can_steering",
        "ChangeState", "EmitEvent", "ControlAuthority",
    ):
        assert forbidden not in launch_text
    for required in (
        'executable="forklift_control_odometry_node"',
        'name="forklift_navigation_control_odometry"',
        'executable="forklift_navigation_intent_node"',
        'name="forklift_navigation_intent"',
        'executable="forklift_navigation_runtime_node"',
        'name="forklift_navigation_runtime"',
    ):
        assert required in launch_text

    control_position = launch_text.index('executable="forklift_control_odometry_node"')
    map_position = launch_text.index('executable="map_server"')
    smoother_position = launch_text.index('executable="velocity_smoother"')
    intent_position = launch_text.index('executable="forklift_navigation_intent_node"')
    aggregate_position = launch_text.index('executable="forklift_navigation_runtime_node"')
    assert control_position < map_position < smoother_position < intent_position < aggregate_position


def test_map_hash_and_template_tokens_fail_closed(tmp_path):
    module = _load_module()
    workspace = _workspace_root()
    (tmp_path / "config").mkdir()
    active = tmp_path / "maps" / "active"
    active.mkdir(parents=True)
    for name in ("mission.yaml", "sensors.yaml", "vehicle.yaml"):
        shutil.copy2(workspace / "config" / name, tmp_path / "config" / name)
    manifest = yaml.safe_load(
        (workspace / "maps" / "active" / "manifest.yaml").read_text(encoding="utf-8")
    )
    for section in ("navigation_yaml", "navigation_image"):
        name = manifest[section]["file"]
        shutil.copy2(workspace / "maps" / "active" / name, active / name)
    (active / "manifest.yaml").write_text(yaml.safe_dump(manifest), encoding="utf-8")
    image = active / manifest["navigation_image"]["file"]
    image.write_bytes(image.read_bytes() + b"corrupt")
    try:
        _contract(module, tmp_path)
    except RuntimeError as error:
        assert "SHA-256 mismatch" in str(error)
    else:
        raise AssertionError("corrupt active map image was accepted")

    contract = _contract(module)
    template = (
        _source_root() / "behavior_trees" / "navigate_to_pose_wait_replan.xml.in"
    ).read_text(encoding="utf-8")
    try:
        module._render_behavior_tree(template.replace("@REPLAN_FREQUENCY_HZ@", "1"), contract)
    except RuntimeError:
        pass
    else:
        raise AssertionError("BT with a missing authority token was accepted")


def test_planner_and_smoother_use_realizable_traction_limit():
    module = _load_module()
    contract, _, params = _render(module)
    motion = yaml.safe_load((_workspace_root() / "config/vehicle.yaml").read_text())["motion"]
    expected = min(motion["cruise_speed_mps"], motion["max_steered_wheel_speed_mps"],
                   motion["max_traction_demand"] * motion["traction_feedback_speed_per_rpm_mps"])
    assert contract["cruise_speed_mps"] == expected
    assert params["controller_server"]["ros__parameters"]["FollowPath"]["desired_linear_vel"] == expected
    assert params["velocity_smoother"]["ros__parameters"]["max_velocity"][0] == expected


def test_arrival_slowdown_tracks_speed_and_smoother_braking(monkeypatch):
    module = _load_module()
    # Reproduce the stale low-speed setting used during the 0.4m/s field run.
    number = module._number
    def stale_distance(mapping, key, *args, **kwargs):
        if key == "approach_velocity_scaling_distance_m":
            return 0.35
        return number(mapping, key, *args, **kwargs)
    monkeypatch.setattr(module, "_number", stale_distance)
    contract = _contract(module)
    speed = contract["cruise_speed_mps"]
    minimum = speed * speed / abs(contract["smoother_max_deceleration_mps2"]) + (
        speed / contract["controller_frequency_hz"])
    assert contract["approach_velocity_scaling_distance_m"] >= minimum


def test_coarse_endpoint_cannot_masquerade_as_centimetre_arrival(monkeypatch):
    module = _load_module()
    integer = module._integer
    def coarse_grid(mapping, key, *args, **kwargs):
        return 2 if key == "planner_downsampling_factor" else integer(mapping, key, *args, **kwargs)
    monkeypatch.setattr(module, "_integer", coarse_grid)
    with pytest.raises(RuntimeError, match="endpoint quantization"):
        _contract(module)


def test_planning_outline_and_slowdown_cover_safety_clearance():
    module = _load_module()
    contract, _, params = _render(module)
    shape = contract["loaded_planning_footprint"]
    assert min(p[1] for p in shape) == pytest.approx(-1.18)
    assert max(p[1] for p in shape) == pytest.approx(1.18)
    assert contract["planning_inscribed_radius_m"] > 1.2
    assert contract["inflation_radius_m"] == 0.8
    assert contract["inflation_radius_m"] < contract["planning_circumscribed_radius_m"]
    assert contract["cost_scaling_distance_m"] > contract["planning_inscribed_radius_m"]
    assert contract["cost_regulation_enabled"] is False
    controller = params["controller_server"]["ros__parameters"]["FollowPath"]
    assert controller["use_cost_regulated_linear_velocity_scaling"] is False
    assert controller["lookahead_dist"] == 1.0
    assert controller["max_lookahead_dist"] == 1.0
    assert params["planner_server"]["ros__parameters"]["GridBased"]["retrospective_penalty"] == 0.2
    # Clearance comes from policy, never by making OLEI a costmap input.
    for costmap_name in ("local_costmap", "global_costmap"):
        c = params[costmap_name][costmap_name]["ros__parameters"]
        assert c["obstacle_layer"]["observation_sources"] == "c32_scan"
