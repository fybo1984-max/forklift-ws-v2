"""只构造当前最小生产图，不启动进程、传感器或CAN。"""

import importlib.util
import os
from pathlib import Path

from launch import LaunchContext
from launch_ros.actions import LifecycleNode


SOURCE_DIR = Path(__file__).resolve().parents[1]
WORKSPACE = SOURCE_DIR.parents[1]
DEPENDENCIES = WORKSPACE / "dependencies" / "install"

if DEPENDENCIES.is_dir():
    existing = os.environ.get("AMENT_PREFIX_PATH", "")
    os.environ["AMENT_PREFIX_PATH"] = str(DEPENDENCIES) + (
        os.pathsep + existing if existing else ""
    )


def _load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _entities(module, values):
    context = LaunchContext()
    context.launch_configurations.update({key: str(value) for key, value in values.items()})
    result = list(module._launch_setup(context))
    assert result
    return result


def test_minimal_production_graph_constructs(tmp_path):
    module = _load(SOURCE_DIR / "launch" / "minimal_production.launch.py", "minimal")
    envelope = tmp_path / "envelope.yaml"
    envelope.write_text("schema_version: 2\nscope: production\n", encoding="utf-8")
    _entities(module, {
        "envelope_record": envelope,
        "initial_pose_source": "station_4",
        "initial_pose_x": "",
        "initial_pose_y": "",
        "initial_pose_yaw": "",
    })


def test_localization_graph_constructs():
    module = _load(
        WORKSPACE / "src/tjy_forklift_localization/launch/frozen_map_localization.launch.py",
        "localization",
    )
    entities = _entities(module, {
        "start_localization": "true",
        "autostart_quality": "false",
        "orchestrate_children": "true",
        "initial_pose_source": "station_4",
        "initial_pose_x": "",
        "initial_pose_y": "",
        "initial_pose_yaw": "",
        "use_sim_time": "false",
    })
    # Both lifecycle servers must exist before the shared manager configures
    # its list. Starting quality after runtime activation would deadlock it.
    executables = {
        entity.node_executable
        for entity in entities if isinstance(entity, LifecycleNode)
    }
    assert {"forklift_localization_runtime_node",
            "forklift_localization_quality_node"}.issubset(executables)


def test_navigation_graph_constructs(tmp_path, monkeypatch):
    module = _load(
        WORKSPACE / "src/tjy_forklift_navigation/launch/navigation_runtime.launch.py",
        "navigation",
    )
    generated = tmp_path / "nav2"
    generated.mkdir()
    monkeypatch.setattr(module.tempfile, "mkdtemp", lambda **_kwargs: str(generated))
    resolve = module._resolve_runtime_contract

    def isolated_contract(*args):
        contract = resolve(*args)
        contract["docking_alignment_bt_path"] = generated / "docking.xml"
        contract["parking_handoff_bt_path"] = generated / "parking.xml"
        return contract

    monkeypatch.setattr(module, "_resolve_runtime_contract", isolated_contract)
    _entities(module, {
        "start_navigation": "true",
        "autostart": "false",
        "orchestrate_children": "true",
    })
    assert 'goal_checker_id="docking_alignment_goal_checker"' in (
        generated / "docking.xml").read_text()
    assert 'goal_checker_id="parking_handoff_goal_checker"' in (
        generated / "parking.xml").read_text()
