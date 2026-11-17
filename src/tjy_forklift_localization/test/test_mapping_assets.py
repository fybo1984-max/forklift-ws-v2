import importlib.util
import os
from pathlib import Path
import sys

import yaml


sys.dont_write_bytecode = True


def _source_root() -> Path:
    return Path(os.environ["TJY_LOCALIZATION_SOURCE_DIR"]).resolve()


def _load_mapping_module():
    launch_file = _source_root() / "launch" / "offline_mapping_2d.launch.py"
    spec = importlib.util.spec_from_file_location("offline_mapping_2d", launch_file)
    module = importlib.util.module_from_spec(spec)
    assert spec.loader is not None
    spec.loader.exec_module(module)
    return module


def _contract(module):
    workspace = Path(os.environ["TJY_WORKSPACE_ROOT"]).resolve()
    return workspace, module._resolve_mapping_contract(
        str(workspace / "config" / "mission.yaml"),
        str(workspace / "config" / "sensors.yaml"),
        str(workspace / "config" / "vehicle.yaml"),
    )


def test_mapping_contract_is_c32_h30_only_and_candidate_scoped():
    module = _load_mapping_module()
    workspace, contract = _contract(module)
    assert contract["scan_topic"] == "/scan"
    assert contract["scan_frame"] == "c32_ground_scan"
    assert contract["imu_topic"] == "/imu/h30_conditioned"
    assert contract["tracking_frame"] == "imu_link"
    assert contract["use_odometry"] is False
    assert contract["use_bag_transforms"] is False
    assert contract["candidate_directory"] == (workspace / "maps/candidates").resolve()
    assert contract["scan_topic"] not in contract["olei_topics"]
    assert contract["imu_topic"] not in contract["olei_topics"]


def test_mapping_lua_and_urdf_are_fully_rendered_from_yaml():
    module = _load_mapping_module()
    _, contract = _contract(module)
    lua_template = (
        _source_root() / "config" / "forklift_2d_mapping.lua.in"
    ).read_text(encoding="utf-8")
    rendered_lua = module._render_mapping_configuration(lua_template, contract)
    assert "@" not in rendered_lua
    assert 'tracking_frame = "imu_link"' in rendered_lua
    assert "num_laser_scans = 1" in rendered_lua
    assert "use_odometry = false" in rendered_lua
    assert "pure_localization_trimmer" not in rendered_lua
    for topic in contract["olei_topics"]:
        assert topic not in rendered_lua

    urdf_template = (
        _source_root() / "config" / "forklift_2d_mapping.urdf.in"
    ).read_text(encoding="utf-8")
    rendered_urdf = module._render_mapping_urdf(urdf_template, contract)
    assert "@" not in rendered_urdf
    assert '<link name="base_footprint"/>' in rendered_urdf
    assert '<link name="c32_ground_scan"/>' in rendered_urdf
    assert '<link name="imu_link"/>' in rendered_urdf
    assert 'xyz="0.905497 0 0"' in rendered_urdf
    assert 'xyz="0.80091100000000004 0 1.4199999999999999"' in rendered_urdf


def test_rosbag_inventory_requires_laserscan_and_conditioned_h30(tmp_path):
    module = _load_mapping_module()
    _, contract = _contract(module)
    metadata = {
        "rosbag2_bagfile_information": {
            "relative_file_paths": ["mapping_0.db3"],
            "topics_with_message_count": [
                {
                    "message_count": 10,
                    "topic_metadata": {
                        "name": contract["scan_topic"],
                        "type": "sensor_msgs/msg/LaserScan",
                    }
                },
                {
                    "message_count": 20,
                    "topic_metadata": {
                        "name": contract["imu_topic"],
                        "type": "sensor_msgs/msg/Imu",
                    }
                },
                {
                    "message_count": 30,
                    "topic_metadata": {
                        "name": "/forklift/olei/front_left/scan",
                        "type": "sensor_msgs/msg/LaserScan",
                    }
                },
            ]
        }
    }
    (tmp_path / "mapping_0.db3").write_bytes(b"offline fixture")
    (tmp_path / "metadata.yaml").write_text(yaml.safe_dump(metadata), encoding="utf-8")
    assert module._validate_rosbag2(str(tmp_path), contract) == tmp_path.resolve()

    metadata["rosbag2_bagfile_information"]["topics_with_message_count"][0][
        "topic_metadata"
    ]["type"] = "sensor_msgs/msg/PointCloud2"
    (tmp_path / "metadata.yaml").write_text(yaml.safe_dump(metadata), encoding="utf-8")
    try:
        module._validate_rosbag2(str(tmp_path), contract)
    except RuntimeError:
        pass
    else:
        raise AssertionError("bag with the wrong C32 message type was accepted")

    metadata["rosbag2_bagfile_information"]["topics_with_message_count"][0][
        "topic_metadata"
    ]["type"] = "sensor_msgs/msg/LaserScan"
    metadata["rosbag2_bagfile_information"]["topics_with_message_count"][0][
        "message_count"
    ] = 0
    (tmp_path / "metadata.yaml").write_text(yaml.safe_dump(metadata), encoding="utf-8")
    try:
        module._validate_rosbag2(str(tmp_path), contract)
    except RuntimeError:
        pass
    else:
        raise AssertionError("bag with no C32 messages was accepted")


def test_candidate_output_cannot_overwrite_or_escape_review_directory(tmp_path):
    module = _load_mapping_module()
    contract = {"candidate_directory": tmp_path}
    expected = tmp_path / "site_mapping_candidate.pbstream"
    assert module._candidate_output(contract, "site_mapping_candidate") == expected
    expected.write_bytes(b"existing")
    try:
        module._candidate_output(contract, "site_mapping_candidate")
    except RuntimeError:
        pass
    else:
        raise AssertionError("existing candidate was accepted for overwrite")
    for invalid in ("../active/map", "map.pbstream", "", "with space"):
        try:
            module._candidate_output(contract, invalid)
        except RuntimeError:
            continue
        raise AssertionError(f"unsafe candidate name was accepted: {invalid!r}")


def test_mapping_launch_is_disabled_by_default():
    module = _load_mapping_module()
    launch_text = (
        _source_root() / "launch" / "offline_mapping_2d.launch.py"
    ).read_text(encoding="utf-8")
    assert 'DeclareLaunchArgument("start_mapping", default_value="false")' in launch_text
    assert module._enabled("false") is False
    assert module._enabled("true") is True
