#!/usr/bin/env python3
"""Offline speed tuning; edits vehicle.yaml only, never starts ROS or CAN."""

import argparse
import fcntl
import math
import os
from pathlib import Path
import re
import subprocess
import tempfile

import yaml

ROOT = Path(__file__).resolve().parents[1]


def speed_values(motion, navigation=None, precision=None, withdrawal=None, retreat=None,
                 insertion=None):
    nav = motion["cruise_speed_mps"] if navigation is None else navigation
    dock = motion["precision_speed_max_mps"] if precision is None else precision
    withdraw = motion["withdrawal_speed_max_mps"] if withdrawal is None else withdrawal
    retreat_speed = motion["retreat_speed_max_mps"] if retreat is None else retreat
    minimum = motion["precision_speed_min_mps"]
    insert = motion.get("insertion_speed_max_mps", minimum) if insertion is None else insertion
    scale = motion["traction_feedback_speed_per_rpm_mps"]
    if not all(math.isfinite(v) and v > 0 for v in (nav, dock, insert, withdraw, retreat_speed, minimum, scale)):
        raise ValueError("速度和标定必须为有限正数")
    if (not minimum <= dock <= nav or not minimum <= withdraw <= nav
            or not minimum <= retreat_speed <= nav or not minimum <= insert <= nav):
        raise ValueError("精靠、插叉、抽叉和退离上限须介于精靠最低速度与导航上限之间")
    minimum_command = min(minimum, motion["docking_pivot_yaw_rate_rad_s"] *
                          motion["effective_wheelbase_m"])
    if minimum_command / scale < motion["min_nonzero_traction_demand"] - 0.5:
        raise ValueError("最低直行或Pivot速度低于CAN可执行牵引量，请检查motion段")
    # Curved docking needs a faster steered wheel than base speed. Navigation
    # still scales down on turns; 1 m/s means straight travel, not every curve.
    wheel = max(nav, max(dock, retreat_speed) / math.cos(math.radians(
        motion["docking_correction_steering_limit_deg"])),
        motion["docking_pivot_yaw_rate_rad_s"] * motion["effective_wheelbase_m"])
    demand = math.ceil(wheel / scale)
    if not motion["min_nonzero_traction_demand"] <= demand <= 65535:
        raise ValueError("所需牵引量超出CAN无符号16位范围")
    return {
        "cruise_speed_mps": float(nav),
        "precision_speed_max_mps": float(dock),
        "insertion_speed_max_mps": float(insert),
        "withdrawal_speed_max_mps": float(withdraw),
        "retreat_speed_max_mps": float(retreat_speed),
        "pickup_outside_speed_max_mps": float(dock) if precision is not None
        else min(motion["pickup_outside_speed_max_mps"], dock),
        # Quantize the feedback envelope upwards as well: e.g. 0.30 m/s
        # encodes as 2312 demand = 0.300022 m/s. Otherwise the vehicle's own
        # valid command would be rejected as overspeed by control odometry.
        "max_steered_wheel_speed_mps": float(demand * scale),
        "max_traction_demand": demand,
    }


def replace_motion_values(original, values):
    # Preserve the reviewed comments and every field outside the motion block.
    match = re.search(r"(?ms)^motion:\n.*?(?=^[^\s#]|\Z)", original)
    if match is None:
        raise ValueError("缺少唯一motion配置段")
    block = match.group()
    for key, value in values.items():
        block, count = re.subn(
            rf"(?m)^(  {re.escape(key)}:)[^\n#]*(.*)$",
            lambda m: f"{m[1]} {value}" + (f" {m[2]}" if m[2] else ""), block)
        if count == 0 and key == "insertion_speed_max_mps":
            block += f"  {key}: {value}\n"
        elif count != 1:
            raise ValueError(f"motion.{key}必须存在且唯一")
    return original[:match.start()] + block + original[match.end():]


def validated_write(path, original, updated, inspector, mission):
    # The stable directory lock covers comparison and rename across concurrent
    # invocations. Locking vehicle.yaml itself would follow the replaced inode.
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY | os.O_CLOEXEC)
    try:
        fcntl.flock(directory, fcntl.LOCK_EX)
        if path.read_text(encoding="utf-8") != original:
            raise ValueError("配置已被其他编辑修改，请重新预览")
        with tempfile.NamedTemporaryFile(mode="w", dir=path.parent, suffix=".yaml",
                                         delete=False, encoding="utf-8") as stream:
            temporary = Path(stream.name)
            try:
                os.fchmod(stream.fileno(), path.stat().st_mode & 0o777)
                stream.write(updated)
                stream.flush()
                os.fsync(stream.fileno())
                subprocess.run([str(inspector), str(temporary), str(mission)],
                               check=True, capture_output=True, text=True)
                if path.read_text(encoding="utf-8") != original:
                    raise ValueError("配置已被其他编辑修改，请重新预览")
                os.replace(temporary, path)
                os.fsync(directory)
            finally:
                temporary.unlink(missing_ok=True)
    finally:
        os.close(directory)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--navigation", type=float, help="普通导航上限，m/s")
    parser.add_argument("--precision", type=float, help="精靠/托盘外进场上限，m/s")
    parser.add_argument("--insertion", type=float, help="直线插叉峰值，m/s；末端按剩余行程减速")
    parser.add_argument("--withdrawal", type=float, help="放货后抽叉峰值，m/s")
    parser.add_argument("--retreat", type=float, help="载货/空叉直线退离上限，m/s")
    parser.add_argument("--apply", action="store_true", help="校验后写入vehicle.yaml；不启动车辆")
    args = parser.parse_args(argv)
    path = ROOT / "config/vehicle.yaml"
    original = path.read_text(encoding="utf-8")
    motion = yaml.safe_load(original)["motion"]
    current_cap = min(motion["max_steered_wheel_speed_mps"],
                      motion["max_traction_demand"] * motion["traction_feedback_speed_per_rpm_mps"])
    print(f"当前导航设定 {motion['cruise_speed_mps']:.6f} m/s，"
          f"编码链直行上限 {min(current_cap, motion['cruise_speed_mps']):.6f} m/s")
    if all(value is None for value in
           (args.navigation, args.precision, args.insertion, args.withdrawal, args.retreat)):
        if args.apply:
            parser.error("--apply需要至少一个速度参数")
        print(f"当前精靠上限 {motion['precision_speed_max_mps']:.6f} m/s，"
              f"取货外侧上限 {motion['pickup_outside_speed_max_mps']:.6f} m/s，"
              f"插叉峰值 {motion.get('insertion_speed_max_mps', motion['precision_speed_min_mps']):.6f} m/s，"
              f"抽叉速度 {motion['withdrawal_speed_max_mps']:.6f} m/s，"
              f"退离上限 {motion['retreat_speed_max_mps']:.6f} m/s")
        return 0
    values = speed_values(motion, args.navigation, args.precision, args.withdrawal,
                          args.retreat, args.insertion)
    for key, value in values.items():
        print(f"motion.{key}: {motion.get(key, motion['precision_speed_min_mps'])} -> {value}")
    print("仅为软件速度配置；高速制动、转向响应与定位延迟仍须实车分级验收。")
    if args.apply:
        inspector = ROOT / "install/tjy_forklift_config/lib/tjy_forklift_config/tjy_runtime_config_inspect"
        validated_write(path, original, replace_motion_values(original, values),
                        inspector, ROOT / "config/mission.yaml")
        print("已写入vehicle.yaml。下次使用前执行 ./forklift build 和 ./forklift check。")
    else:
        print("预览完成；加 --apply 写入配置。")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (OSError, ValueError, KeyError, yaml.YAMLError, subprocess.CalledProcessError) as error:
        raise SystemExit(f"速度配置失败：{error}")
