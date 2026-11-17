"""Offline CLI checks. Only temporary snapshots; no CAN or global Owner lease."""
import fcntl
import os
from pathlib import Path
import subprocess

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[1]
BINARY = ROOT / 'install/tjy_forklift_mission/lib/tjy_forklift_mission/forklift_mission_initialize'
CONFIRM = ['--confirm-forks-clear', '--confirm-empty-vehicle',
           '--confirm-pallet-grounded-at-pickup']


@pytest.fixture
def case(tmp_path):
    mission = yaml.safe_load((ROOT / 'config/mission.yaml').read_text())
    snapshot = tmp_path / 'snapshot.yaml'
    mission['runtime']['snapshot_path'] = str(snapshot)
    config = tmp_path / 'mission.yaml'
    config.write_text(yaml.safe_dump(mission))
    saved = dict(format_version=3, current_step=0, action_progress=5, task_epoch=7,
                 revision=21, state='manual_review_hold',
                 recovery_boundary='insertion_in_progress', load_state='loaded',
                 plan=[dict(station_id=n, operation=op) for n, op in
                       [(1, 'pickup'), (2, 'dropoff'), (1, 'pickup'),
                        (3, 'dropoff'), (4, 'navigation')]])
    snapshot.write_text(yaml.safe_dump(saved))
    command = [str(BINARY), '--vehicle-config', str(ROOT / 'config/vehicle.yaml'),
               '--mission-config', str(config), '--manual-pickup-reset']
    return snapshot, command


def invoke(command, *args):
    return subprocess.run([*command, *args], text=True, capture_output=True, timeout=10)


def test_preview_does_not_modify_snapshot_or_create_backup(case):
    snapshot, command = case
    before = snapshot.read_bytes()
    files = set(snapshot.parent.iterdir())
    result = invoke(command)
    assert result.returncode == 0, result.stderr
    assert '仅预览' in result.stdout and 'action=0' in result.stdout
    assert snapshot.read_bytes() == before
    assert set(snapshot.parent.iterdir()) == files


@pytest.mark.parametrize('boundary,progress', [('fork_inserted', 5), ('lift_in_progress', 6)])
def test_completed_insertion_or_lift_preview_never_applies_without_manual_facts(case, boundary, progress):
    snapshot, command = case
    saved = yaml.safe_load(snapshot.read_text())
    saved.update(recovery_boundary=boundary, action_progress=progress, state='awaiting_completion')
    snapshot.write_text(yaml.safe_dump(saved))
    before = snapshot.read_bytes()
    result = invoke(command)
    assert result.returncode == 0, result.stderr
    assert '仅预览' in result.stdout and 'action=0' in result.stdout
    for missing in range(len(CONFIRM)):
        args = CONFIRM[:missing] + CONFIRM[missing + 1:]
        result = invoke(command, '--apply', '--expect-epoch', '7', '--expect-revision', '21', *args)
        assert result.returncode != 0
        assert snapshot.read_bytes() == before
        assert not list(snapshot.parent.glob('*.before-manual-reset.*'))


@pytest.mark.parametrize('args', [
    ['--expect-revision', '20'], ['--expect-epoch', '6'],
    ['--apply'], ['--apply', *CONFIRM],
    ['--apply', '--expect-epoch', '7', '--expect-revision', '21', *CONFIRM[:-1]],
    ['--expect-epoch', '-1'], ['--expect-revision', '18446744073709551616'],
    ['--replace-existing'], ['--confirm-before-contact'],
])
def test_incomplete_conflicting_or_stale_requests_do_not_write(case, args):
    snapshot, command = case
    before = snapshot.read_bytes()
    assert invoke(command, *args).returncode != 0
    assert snapshot.read_bytes() == before
    assert not list(snapshot.parent.glob('*.before-manual-reset.*'))


def test_runtime_snapshot_lock_rejects_apply_before_owner_access(case):
    snapshot, command = case
    before = snapshot.read_bytes()
    descriptor = os.open(snapshot.parent, os.O_RDONLY)
    try:
        fcntl.flock(descriptor, fcntl.LOCK_EX | fcntl.LOCK_NB)
        result = invoke(command, '--apply', '--expect-epoch', '7', '--expect-revision', '21', *CONFIRM)
        assert result.returncode != 0
        assert 'snapshot already in use' in result.stderr
        assert snapshot.read_bytes() == before
        assert not list(snapshot.parent.glob('*.before-manual-reset.*'))
    finally:
        os.close(descriptor)


@pytest.mark.parametrize('step', [1, 3])
def test_manually_returned_pickup_preview_rewinds_only_adjacent_pickup(case, step):
    snapshot, command = case
    saved = yaml.safe_load(snapshot.read_text())
    saved.update(current_step=step, action_progress=0, state='awaiting_completion',
                 recovery_boundary='reversible', task_epoch=21, revision=68)
    snapshot.write_text(yaml.safe_dump(saved))
    before = snapshot.read_bytes()
    result = invoke(command)
    assert result.returncode == 0, result.stderr
    assert f'拟恢复到取货步骤 step={step - 1}' in result.stdout
    assert 'action=0、empty、reversible' in result.stdout
    assert snapshot.read_bytes() == before
    assert not list(snapshot.parent.glob('*.before-manual-reset.*'))
