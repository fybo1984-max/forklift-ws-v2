import importlib.util
from pathlib import Path

from launch import LaunchContext
from launch.actions import EmitEvent
from launch.events import Shutdown


SOURCE_DIR = Path(__file__).resolve().parents[1]
LAUNCH = SOURCE_DIR / "launch" / "minimal_production.launch.py"


def _module():
    spec = importlib.util.spec_from_file_location("minimal_production", LAUNCH)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_owner_exit_requests_shutdown_when_graph_is_running():
    actions = _module()._on_owner_exit(None, LaunchContext())
    assert len(actions) == 1
    assert isinstance(actions[0], EmitEvent)
    assert isinstance(actions[0].event, Shutdown)


def test_owner_exit_during_maintenance_does_not_repeat_shutdown():
    context = LaunchContext()
    context._set_is_shutdown(True)
    assert _module()._on_owner_exit(None, context) == []


def test_minimal_graph_contains_one_owner_and_no_retired_layers():
    text = LAUNCH.read_text(encoding="utf-8")
    for required in (
        "forklift_minimal_motion_runtime",
        "forklift_minimal_motion_runtime",
        "frozen_map_localization.launch.py",
        "navigation_runtime.launch.py",
        "forklift_near_field_safety_node",
        "forklift_h30_serial_node",
        "forklift_olei_udp_node",
        "c32_driver.launch.py",
        "d435i_perception_pipeline.launch.py",
    ):
        assert required in text
    for retired in (
        "forklift_mission_node",
        "forklift_bringup_coordinator",
        "forklift_runtime_diagnostics_node",
        "forklift_sensors_runtime_node",
        "forklift_live_test_envelope_node",
    ):
        assert retired not in text
    assert text.count('"forklift_can_owner"') == 1


def test_d435i_activates_independently_without_an_extra_manager():
    text = LAUNCH.read_text(encoding="utf-8")
    assert "d435i_perception_pipeline.launch.py" in text
    assert '"activate_perception": "true"' in text
    assert "d435i_precision_lifecycle_manager" not in text
    # Camera absence cannot prevent the existing navigation/Owner lifecycle chain.
    manager = text[text.index('name="minimal_runtime_lifecycle_manager"'):]
    assert "forklift_d435i_pallet_detector" not in manager
    assert "forklift_d435i_precision_observation" not in manager
    assert '"forklift_localization_quality"' in manager
    assert '"FASTRTPS_DEFAULT_PROFILES_FILE"' in manager
    assert '"control_udp_transport.xml"' in manager


def test_simple_task_retries_only_one_aborted_nav2_goal():
    source = (SOURCE_DIR / "src" / "simple_pre_dock_task_node.cpp").read_text(
        encoding="utf-8"
    )
    assert "task_failed_" not in source
    assert "ResultCode::ABORTED" in source
    assert "max_navigation_retries_per_step" in source
    assert "navigation_retry_count_" in source
    assert "require_task_review" in source
    assert "SimpleTaskExecutor" in source
    assert "PRIMARY_STATE_ACTIVE" in source
    assert "StationPivotController" in source


def test_owner_and_task_share_one_production_process():
    launch = LAUNCH.read_text(encoding="utf-8")
    main = (SOURCE_DIR / "src" / "minimal_motion_runtime_node_main.cpp").read_text(
        encoding="utf-8"
    )
    assert "forklift_simple_pre_dock_task" not in launch
    assert "make_simple_task_node" in main
    assert "owner_thread" in main


def test_parking_bearing_refresh_reuses_the_stationary_authority_handoff():
    source = (SOURCE_DIR / "src/simple_pre_dock_task_node.cpp").read_text()
    refresh = source.split("++final_reverse_alignment_corrections_;", 1)[1].split("return;", 1)[0]
    assert "authority_action_token_ = 0U" in refresh
    assert "authority_granted_ = false" in refresh
    assert source.index("ensure_action_authority(command)") < source.index("switch (command.action)")


def test_final_parking_completion_requires_fresh_accepted_map_pose():
    source = (SOURCE_DIR / "src/simple_pre_dock_task_node.cpp").read_text()
    completion = source.split(
        "if (snapshot.terminal && snapshot.success && !snapshot.alignment_retry_required)", 1)[1]
    completion = completion.split("} else if (snapshot.alignment_retry_required)", 1)[0]
    final_check = completion.split("if (command.action == TaskAction::kFinalHeadingPivot)", 1)[1]
    assert final_check.index("latest_map_pose()") < final_check.index("complete_action(")
    assert "if (!measured.has_value()) {return;}" in final_check
    assert "final_parking_pose_accepted(runtime_.mission, *measured)" in final_check
    assert final_check.index("require_task_review(") < final_check.index("complete_action(")
