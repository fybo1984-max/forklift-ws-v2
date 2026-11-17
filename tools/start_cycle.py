#!/usr/bin/env python3
"""Prepare a field-confirmed new cycle through the existing production commands."""

import argparse
from datetime import datetime
import fcntl
import os
from pathlib import Path
import shutil
import subprocess
import tempfile

import yaml


ROOT = Path(__file__).resolve().parents[1]


def run_cycle(workspace):
    entry = workspace / "forklift"
    environment = dict(os.environ, ROS_DOMAIN_ID="0",
                       FASTRTPS_DEFAULT_PROFILES_FILE=str(workspace / "config/control_udp_transport.xml"))
    subprocess.run([str(entry), "check"], check=True, env=environment)
    vehicle = yaml.safe_load((workspace / "config/vehicle.yaml").read_text())
    mission = yaml.safe_load((workspace / "config/mission.yaml").read_text())
    rollback = workspace / "evidence/release_baselines/repeat_20261117_6_55"
    if not (rollback / "workspace.tar.gz").is_file():
        raise ValueError("完整实车成功版回滚文件不存在")
    # These are the existing Owner locks. Checking them grants no CAN ownership.
    locks = []
    try:
        for name in ("tjy-forklift-dual-can-owner.lock",
                     "forklift-can-writer-can_drive_lift.lock",
                     "forklift-can-writer-can_steering.lock"):
            stream = (Path(vehicle["can"]["owner_lock_directory"]) / name).open("a+")
            locks.append(stream)
            fcntl.flock(stream, fcntl.LOCK_EX | fcntl.LOCK_NB)
    finally:
        for stream in reversed(locks):
            stream.close()

    session = Path(tempfile.mkdtemp(
        prefix=datetime.now().astimezone().strftime("cycle_%Y%m%d_%H%M%S_"),
        dir=workspace / "evidence/production_cycle"))
    snapshot = Path(mission["runtime"]["snapshot_path"])
    if snapshot.exists():
        shutil.copyfile(snapshot, session / "snapshot.before-initialize.yaml")
    for name in ("vehicle.yaml", "sensors.yaml", "mission.yaml"):
        shutil.copyfile(workspace / "config" / name, session / name)
    envelope = session / "envelope.yaml"
    record = {
        "schema_version": 2,
        "scope": "production",
        "test_id": session.name,
        "vehicle_state": "操作员执行--confirm-field-ready确认车在4号、空载完全退叉、"
                         "1号备盘、2/3清空、充电线已拔、急停值守、清场及第二盘补货具备。",
        "rollback_point": str(rollback),
        "explicitly_approved": True,
        "single_writer_verified": True,
        "operator_attending_estop": True,
        "rollback_point_recorded": True,
        "revision": 1,
    }
    envelope.write_text(yaml.safe_dump(record, allow_unicode=True, sort_keys=False))
    command = [str(entry), "run", "--envelope", str(envelope), "--initial-pose-station", "4"]
    print(f"本轮记录 {session}", flush=True)
    try:
        # Preflight must succeed before replacing the persisted mission.
        subprocess.run([*command, "--preflight-only"], check=True, env=environment)
        subprocess.run([str(entry), "mission-initialize", "--confirm-empty-field",
                        "--confirm-empty-vehicle", "--replace-existing"], check=True, env=environment)
        shutil.copyfile(snapshot, session / "snapshot.initialized.yaml")
        subprocess.run(command, check=True, env=environment)
    finally:
        record["explicitly_approved"] = False
        envelope.write_text(yaml.safe_dump(record, allow_unicode=True, sort_keys=False))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--confirm-field-ready", required=True, action="store_true",
                        help="确认4号空载退叉、1号备盘、2/3清空、拔充电线、急停值守及补货")
    parser.parse_args(argv)
    if os.geteuid() != 0:
        parser.error("请使用sudo启动完整循环")
    run_cycle(ROOT)


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        raise SystemExit(130)
    except (OSError, ValueError, yaml.YAMLError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"循环启动停止 {error}")
