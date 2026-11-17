"""Exercise the one-command launcher without starting ROS or opening CAN."""
import fcntl
import importlib.util
from pathlib import Path
import subprocess

import pytest
import yaml


ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("start_cycle", ROOT / "tools/start_cycle.py")
start = importlib.util.module_from_spec(spec)
spec.loader.exec_module(start)


@pytest.fixture
def workspace(tmp_path):
    (tmp_path / "config").mkdir()
    locks = tmp_path / "locks"
    locks.mkdir()
    snapshot = tmp_path / "snapshot.yaml"
    snapshot.write_text("old completed task")
    for name, value in {
        "vehicle.yaml": {"can": {"owner_lock_directory": str(locks)}},
        "mission.yaml": {"runtime": {"snapshot_path": str(snapshot)}},
        "sensors.yaml": {},
    }.items():
        (tmp_path / "config" / name).write_text(yaml.safe_dump(value))
    rollback = tmp_path / "evidence/release_baselines/repeat_20261117_6_55"
    rollback.mkdir(parents=True)
    (rollback / "workspace.tar.gz").write_bytes(b"rollback fixture")
    (tmp_path / "evidence/production_cycle").mkdir()
    return tmp_path


@pytest.mark.parametrize("failure", [None, "check", "preflight", "initialize"])
def test_sequence_preserves_old_task_and_stops_on_failed_preconditions(workspace, monkeypatch, failure):
    calls = []

    def run(command, check, env):
        assert check
        assert env["ROS_DOMAIN_ID"] == "0"
        assert env["FASTRTPS_DEFAULT_PROFILES_FILE"] == str(workspace / "config/control_udp_transport.xml")
        action = {"check": "check", "mission-initialize": "initialize"}.get(command[1],
            "preflight" if "--preflight-only" in command else "run")
        calls.append(action)
        if action == failure:
            raise subprocess.CalledProcessError(2, command)
        if action == "initialize":
            (workspace / "snapshot.yaml").write_text("new task")
        if action == "run":
            envelope = Path(command[command.index("--envelope") + 1])
            assert yaml.safe_load(envelope.read_text())["explicitly_approved"]

    monkeypatch.setattr(start.subprocess, "run", run)
    if failure:
        with pytest.raises(subprocess.CalledProcessError):
            start.run_cycle(workspace)
    else:
        start.run_cycle(workspace)
    order = ["check", "preflight", "initialize", "run"]
    expected = order
    if failure is not None:
        expected = order[:order.index(failure) + 1]
    assert calls == expected
    sessions = list((workspace / "evidence/production_cycle").iterdir())
    if failure == "check":
        assert sessions == []
    else:
        session, = sessions
        assert (session / "snapshot.before-initialize.yaml").read_text() == "old completed task"
        assert not yaml.safe_load((session / "envelope.yaml").read_text())["explicitly_approved"]
    if failure:
        assert (workspace / "snapshot.yaml").read_text() == "old completed task"


def test_existing_owner_lock_prevents_task_replacement(workspace, monkeypatch):
    monkeypatch.setattr(start.subprocess, "run", lambda *args, **kwargs: None)
    with (workspace / "locks/tjy-forklift-dual-can-owner.lock").open("w") as held:
        fcntl.flock(held, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(BlockingIOError):
            start.run_cycle(workspace)
    assert (workspace / "snapshot.yaml").read_text() == "old completed task"
    assert list((workspace / "evidence/production_cycle").iterdir()) == []


def test_field_confirmation_is_required():
    with pytest.raises(SystemExit) as error:
        start.main([])
    assert error.value.code == 2
