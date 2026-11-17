#!/usr/bin/env python3
"""Offline Phase-0 validator. It never imports ROS or opens device interfaces."""

from hashlib import sha256
import ipaddress
import math
from pathlib import Path
import re
import sys

import yaml


ROOT = Path(__file__).resolve().parents[1]


def load_yaml(relative):
    path = ROOT / relative
    value = yaml.safe_load(path.read_text(encoding="utf-8"))
    if not isinstance(value, dict):
        raise ValueError(f"{relative} must contain a mapping")
    return value


def digest(path):
    result = sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            result.update(block)
    return result.hexdigest()


def require(condition, message):
    if not condition:
        raise ValueError(message)


def check_nav2_resolution(mission, metadata):
    nav = mission["navigation"]["nav2"]
    resolution = metadata["resolution"] * nav["planner_downsampling_factor"]
    origin = metadata["origin"]
    for station, settings in mission["stations"].items():
        pose = settings.get("pivot_axis_pose", settings.get("pre_dock_pose"))
        if pose is None:
            continue
        error = math.hypot(*[
            origin[i] + (math.floor((pose[axis] - origin[i]) / resolution) + 0.5)
            * resolution - pose[axis] for i, axis in enumerate(("x", "y"))
        ])
        require(error <= nav["goal_xy_tolerance_m"],
                f"{station}: planner grid endpoint error {error:.4f}m exceeds arrival tolerance")


def main():
    vehicle = load_yaml("config/vehicle.yaml")
    sensors = load_yaml("config/sensors.yaml")
    mission = load_yaml("config/mission.yaml")
    manifest = load_yaml("maps/active/manifest.yaml")
    check_nav2_resolution(mission, load_yaml(mission["maps"]["navigation_yaml"]))

    require(vehicle.get("schema_version") == 1, "vehicle schema mismatch")
    require(sensors.get("schema_version") == 1, "sensor schema mismatch")
    require(mission.get("schema_version") == 1, "mission schema mismatch")
    require(vehicle["motion"]["model"] == "single_steered_driven_wheel",
            "old chassis motion model is prohibited")
    stationary_confirmation = vehicle["motion"].get("stationary_confirmation_s")
    require(type(stationary_confirmation) in (int, float) and
            math.isfinite(stationary_confirmation) and stationary_confirmation > 0,
            "motion.stationary_confirmation_s must be positive finite seconds")
    motion = vehicle["motion"]
    insertion_speed = motion.get("insertion_speed_max_mps", motion["precision_speed_min_mps"])
    require(type(insertion_speed) in (int, float) and math.isfinite(insertion_speed) and
            motion["precision_speed_min_mps"] <= insertion_speed <= motion["cruise_speed_mps"],
            "insertion speed exceeds the motion envelope")
    for key in ("withdrawal_speed_max_mps", "retreat_speed_max_mps", "transfer_acceleration_mps2"):
        value = motion.get(key)
        require(type(value) in (int, float) and math.isfinite(value) and value > 0,
                f"motion.{key} must be positive finite SI units")
    require(motion["precision_speed_min_mps"] <= motion["withdrawal_speed_max_mps"]
            <= motion["cruise_speed_mps"], "withdrawal speed exceeds the motion envelope")
    require(motion["precision_speed_min_mps"] <= motion["retreat_speed_max_mps"]
            <= motion["cruise_speed_mps"], "retreat speed exceeds the motion envelope")
    scale = motion["traction_feedback_speed_per_rpm_mps"]
    require(math.isfinite(scale) and scale > 0, "traction speed scale must be finite and positive")
    minimum_command = min(motion["precision_speed_min_mps"],
                          motion["docking_pivot_yaw_rate_rad_s"] * motion["effective_wheelbase_m"])
    require(minimum_command / scale >= motion["min_nonzero_traction_demand"] - 0.5,
            "crawl or Pivot speed is below minimum encodable traction demand")
    require(vehicle["can"]["topology"] == "dual_direct",
            "CAN topology must remain dual_direct")
    require(vehicle["can"]["owner_lock_directory"] == "/run/lock",
            "CAN owner lock domain changed")
    interface_setup = vehicle["can"]["interface_setup"]
    require(interface_setup == {
        "usb_path": "platform-3610000.usb-usb-0:2.3:1.0",
        "tx_queue_length": 10,
        "restart_ms": 100,
        "bus_error_reporting": True,
        "steering": {"device_port": 0, "sample_point": 0.750, "sjw": 1},
        "drive_lift": {"device_port": 1, "sample_point": 0.875, "sjw": 1},
    }, "dual-PCAN physical identity or link timing changed")
    owner_runtime = vehicle["can"]["owner_runtime"]
    owner_enabled = owner_runtime.get("enabled")
    park_only_enabled = owner_runtime.get("park_only_acceptance_enabled")
    motion_acceptance_enabled = owner_runtime.get("motion_acceptance_enabled")
    owner_accepted = owner_runtime.get("field_acceptance_accepted")
    require(type(owner_enabled) is bool and type(park_only_enabled) is bool and
            type(motion_acceptance_enabled) is bool and type(owner_accepted) is bool,
            "CAN owner gates must be boolean")
    require(not owner_enabled or owner_accepted,
            "CAN owner cannot run before field acceptance")
    require(sum((owner_enabled, park_only_enabled, motion_acceptance_enabled)) <= 1,
            "production, PARK-only and motion-acceptance modes are exclusive")
    require(owner_runtime.get("authority_epoch_state_path") ==
            "/var/lib/tjy_forklift/authority_epoch.state",
            "CAN owner authority epoch state path changed")
    require(set(owner_runtime) == {
        "enabled", "park_only_acceptance_enabled", "motion_acceptance_enabled",
        "field_acceptance_accepted", "authority_epoch_state_path"},
            "CAN owner runtime contains an unknown field")
    require(vehicle["can"]["drive_lift"]["group_period_s"] == 0.06,
            "drive/lift CAN period changed")
    require(vehicle["can"]["steering"]["group_period_s"] == 0.10,
            "steering CAN period differs from the accepted legacy 100 ms cadence")
    require(vehicle["can"]["frame_gap_s"] == 0.003,
            "CAN intra-group gap changed")
    require(vehicle["can"]["intent_timeout_s"] == 0.25,
            "CAN intent lease changed")
    require(vehicle["can"]["safety_gate_timeout_s"] == 0.25,
            "CAN safety-gate lease changed")
    require(vehicle["can"]["startup"] == {
        "fault_clear_settle_s": 0.30,
        "contactor_settle_s": 0.20,
    }, "CAN cold-start timing changed")
    motion_feedback_rpm = vehicle["can"]["traction_no_response"]["minimum_motion_feedback_rpm"]
    require(isinstance(motion_feedback_rpm, (int, float)) and
            math.isfinite(motion_feedback_rpm) and
            1.0 < motion_feedback_rpm < vehicle["motion"]["min_nonzero_traction_demand"],
            "traction response threshold must distinguish feedback noise from admitted motion")
    motion_confirmation = vehicle["can"]["traction_no_response"]["motion_confirmation_s"]
    require(isinstance(motion_confirmation, (int, float)) and
            math.isfinite(motion_confirmation) and
            0 < motion_confirmation < vehicle["can"]["traction_no_response"]["recovery_timeout_s"],
            "traction response confirmation must precede the recovery timeout")
    owner_topics = vehicle["can"]["owner_ros"]
    require(owner_topics["docking_transfer_status_topic"] ==
            "/forklift/hardware/docking_transfer_status",
            "sole-owner docking status topic changed")
    require(owner_topics["mission_load_state_topic"] ==
            "/forklift/mission/load_state",
            "mission load-state topic changed")
    require(owner_topics["parking_hold_request_topic"] ==
            "/forklift/hardware/parking_hold_request",
            "stop-only parking hold topic changed")
    require(owner_topics["lifecycle_change_state_service"] ==
            "/forklift_can_owner/change_state",
            "sole-owner lifecycle service changed")
    require(len(set(owner_topics.values())) == len(owner_topics),
            "CAN-owner ROS topics must remain distinct")
    require(vehicle["can"]["required_feedback"] ==
            ["traction", "steering", "fork_height", "controller_fault"],
            "required CAN feedback set changed")
    require(vehicle["can"]["feedback_timeout_s"] == {
        "traction": 0.50, "steering": 0.75,
        "fork_height": 0.25, "controller_fault": 0.50},
            "CAN feedback leases changed")
    feedback_recovery_timeout = vehicle["can"]["feedback_recovery_timeout_s"]
    require(isinstance(feedback_recovery_timeout, (int, float)) and
            math.isfinite(feedback_recovery_timeout) and
            feedback_recovery_timeout >
            max(vehicle["can"]["feedback_timeout_s"].values()),
            "CAN feedback recovery timeout must exceed every feedback lease")
    expected_speed_per_rpm = 0.3 / 27.84 * 2.0 * 3.1415 / 60.0 * 0.115
    require(vehicle["motion"]["traction_feedback_speed_per_rpm_mps"] ==
            expected_speed_per_rpm,
            "traction feedback scale changed")
    require(vehicle["motion"]["docking_correction_steering_limit_deg"] == 12.0,
            "docking correction steering limit changed")
    require(vehicle["steering_feedback"]["raw_zero"] == 55442,
            "steering zero calibration changed")
    require(vehicle["steering_feedback"]["raw_counts_per_degree"] == 41455.77777,
            "steering scale changed")
    require(vehicle["steering_feedback"]["raw_right_90deg"] == -3675578,
            "right steering endpoint changed")
    require(vehicle["steering_feedback"]["raw_left_90deg"] == 3786462,
            "left steering endpoint changed")
    require(vehicle["fork"]["feedback"]["reference_encoder_raw"] == 19982,
            "fork encoder reference changed")
    require(vehicle["fork"]["feedback"]["reference_height_m"] == 0.096,
            "fork encoder reference height changed")
    require(vehicle["fork"]["feedback"]["meters_per_count"] == 0.255 / 4571,
            "fork encoder scale changed")

    c32 = sensors["c32"]
    require(sensors["bringup"] == {
        "aggregate_runtime_enabled": True,
        "field_acceptance_accepted": True,
        "lifecycle_change_state_service": "/forklift_sensors_runtime/change_state",
        "diagnostics_topic": "/forklift/diagnostics",
        "evidence_timeout_s": 0.75,
        "heartbeat_period_s": 0.10,
        "rate_window_s": 1.00,
        "maximum_future_skew_s": 0.05,
        "minimum_rates_hz": {
            "c32_raw_cloud": 5.0,
            "c32_filtered_cloud": 5.0,
            "c32_scan": 5.0,
            "h30_raw_imu": 100.0,
            "h30_conditioned_imu": 100.0,
            "h30_health": 5.0,
            "olei_scan": 10.0,
            "olei_health": 5.0,
            "d435i_cloud": 5.0,
            "d435i_detector": 5.0,
            "d435i_precision": 5.0,
        },
        "expected_nodes": {
            "static_tf": "/forklift_static_tf_publisher",
            "c32_driver": "/cx/lslidar_driver_node",
            "c32_self_filter": "/forklift_c32_self_filter",
            "c32_scan_projection": "/forklift_c32_scan_projection",
            "h30_receiver": "/forklift_h30_serial",
            "h30_conditioner": "/forklift_h30_imu_conditioner",
            "olei_receiver": "/forklift_olei_udp",
            "d435i_driver": "/forklift/d435i",
            "d435i_detector": "/forklift_d435i_pallet_detector",
            "d435i_precision": "/forklift_d435i_precision_observation",
        },
    }, "complete sensor aggregate contract changed")
    require(c32["role"] == "localization_mapping_global_and_local_planning",
            "C32 planning/localization role changed")
    require(c32.get("dds_transport") in {"default", "udp"},
            "C32 DDS transport must be default or udp")
    for key in ("device_ip", "destination_ip"):
        try:
            ipaddress.IPv4Address(c32[key])
        except ipaddress.AddressValueError as error:
            raise ValueError(f"C32 {key} must be an IPv4 address") from error
    require(all(type(c32[key]) is int and 1 <= c32[key] <= 65535
                for key in ("msop_port", "difop_port")) and
            c32["msop_port"] != c32["difop_port"],
            "C32 UDP ports must be distinct values within 1..65535")
    require(re.fullmatch(r"[A-Za-z][A-Za-z0-9_/]*", c32["frame_id"])
            is not None, "C32 frame must be relative")
    require(re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*",
                         c32["raw_pointcloud_topic"]) is not None,
            "C32 raw point-cloud topic must be absolute")
    driver = c32["driver_runtime"]
    require(set(driver) == {
        "enabled", "lidar_type", "pcap", "packet_rate", "add_multicast",
        "group_ip", "use_time_service", "use_first_point_time",
        "use_absolute_time", "min_range", "max_range", "is_pretreatment",
        "x_offset", "y_offset", "z_offset", "roll", "pitch", "yaw",
        "read_once", "read_fast", "repeat_delay", "filter_angle_file",
        "angle_disable_min", "angle_disable_max", "pcl_type", "scan_num",
        "horizontal_angle_resolution", "publish_scan",
        "is_MatrixTransformation", "transform_main", "transform_imu",
    }, "C32 driver runtime contains an unknown field")
    require(driver["enabled"] is True,
            "C32 UDP driver must remain enabled for the attended cycle")
    require(driver["lidar_type"] == "CX" and driver["pcap"] == "",
            "C32 production wrapper accepts only live CX input")
    require(not driver["use_time_service"] and
            driver["use_first_point_time"] and
            not driver["use_absolute_time"],
            "C32 point timing is incompatible with the admitted contract")
    require(driver["packet_rate"] > 0.0 and
            0.0 <= driver["min_range"] < driver["max_range"] and
            0.0 < driver["horizontal_angle_resolution"] <= 360.0,
            "C32 driver numeric bounds are invalid")
    require(not driver["is_pretreatment"] and
            all(driver[key] == 0.0 for key in
                ("x_offset", "y_offset", "z_offset", "roll", "pitch", "yaw")),
            "C32 mounting transform must remain owned by static TF")
    require(not driver["read_once"] and not driver["read_fast"] and
            driver["repeat_delay"] == 0.0 and
            driver["filter_angle_file"] == "" and
            driver["angle_disable_min"] == 0 and
            driver["angle_disable_max"] == 0 and
            driver["scan_num"] == 0 and
            not driver["pcl_type"] and not driver["publish_scan"] and
            not driver["is_MatrixTransformation"] and
            driver["transform_main"] == [] and driver["transform_imu"] == [],
            "C32 production output or transform ownership changed")
    try:
        ipaddress.IPv4Address(driver["group_ip"])
    except ipaddress.AddressValueError as error:
        raise ValueError("C32 group_ip must be an IPv4 address") from error
    require(not driver["add_multicast"],
            "C32 production wrapper does not admit multicast mode")
    projection = c32["pointcloud_to_scan"]
    require(projection["enabled"] is True,
            "C32 scan projection must remain enabled for the attended cycle")
    require(projection == {
        "enabled": True,
        "transform_tolerance_s": 0.05,
        "queue_size": 1,
        "min_height_m": 0.10,
        "max_height_m": 2.10,
        "angle_min_rad": -3.141592653589793,
        "angle_max_rad": 3.141592653589793,
        "angle_increment_rad": 0.003490658503988659,
        "scan_time_s": 0.10,
        "range_min_m": 0.15,
        "range_max_m": 30.0,
        "use_inf": True,
        "inf_epsilon_m": 1.0,
    }, "C32 scan projection contract changed")
    ray_spacing = 2.0 * mission["navigation"]["nav2"]["raytrace_max_range_m"] * math.sin(
        projection["angle_increment_rad"] / 2.0)
    require(ray_spacing <= load_yaml(mission["maps"]["navigation_yaml"])["resolution"],
            "C32 clearing ray spacing exceeds the navigation map cell width")
    ground = c32["scan_ground_filter"]
    require(set(ground) == {
        "enabled", "output_topic", "candidate_min_range_m", "candidate_max_range_m",
        "candidate_height_limit_m", "max_tilt_deg", "max_offset_m", "inlier_distance_m",
        "removal_distance_m", "minimum_inliers", "minimum_inlier_fraction",
        "minimum_span_m", "sample_limit", "ransac_iterations",
    }, "C32 scan ground filter contains missing or unknown fields")
    require(type(ground["enabled"]) is bool, "C32 scan ground enabled must be boolean")
    require(re.fullmatch(r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", ground["output_topic"])
            is not None and len({c32["raw_pointcloud_topic"], c32["filtered_pointcloud_topic"],
                                c32["scan_topic"], ground["output_topic"]}) == 4,
            "C32 scan ground output must have a distinct absolute topic")
    numeric_keys = set(ground) - {"enabled", "output_topic"}
    require(all(type(ground[key]) in (int, float) and math.isfinite(ground[key])
                for key in numeric_keys), "C32 scan ground values must be finite numbers")
    require(all(type(ground[key]) is int for key in
                ("minimum_inliers", "sample_limit", "ransac_iterations")),
            "C32 scan ground counts must be integers")
    require(0.0 <= ground["candidate_min_range_m"] < ground["candidate_max_range_m"] and
            ground["candidate_height_limit_m"] > ground["max_offset_m"] + ground["removal_distance_m"] and
            0.0 < ground["max_tilt_deg"] < 90.0 and ground["max_offset_m"] > 0.0 and
            0.0 < ground["inlier_distance_m"] <= ground["removal_distance_m"] and
            3 <= ground["minimum_inliers"] <= ground["sample_limit"] and
            0.0 < ground["minimum_inlier_fraction"] <= 1.0 and
            ground["minimum_span_m"] > 0.0 and ground["ransac_iterations"] > 0,
            "C32 scan ground plane-estimation limits are contradictory")
    d435i = sensors["d435i"]
    require(d435i["precision_docking_enabled"] is True,
            "D435i precision docking must remain enabled after field admission")
    require(d435i["production_pipeline"] == {"enabled": True},
            "D435i production pipeline must remain enabled for precision docking")
    require(d435i["driver_runtime"] == {
        "enabled": True,
        "camera_namespace": "forklift",
        "camera_name": "d435i",
        "serial_no": "348122072227",
        "usb_port_id": "",
        "device_type": "d435i",
        "base_frame_id": "link",
        "initial_reset": False,
        "enable_color": True,
        "color_profile": "0,0,0",
        "color_format": "RGB8",
        "enable_depth": True,
        "depth_profile": "0,0,0",
        "depth_format": "Z16",
        "enable_infra": False,
        "enable_infra1": False,
        "enable_infra2": False,
        "enable_gyro": False,
        "enable_accel": False,
        "unite_imu_method": 0,
        "enable_sync": False,
        "publish_tf": True,
        "tf_publish_rate_hz": 0.0,
        "pointcloud_enabled": True,
        "pointcloud_stream_filter": 2,
        "pointcloud_stream_index_filter": 0,
        "pointcloud_ordered": False,
        "pointcloud_allow_no_texture_points": False,
        "align_depth": False,
        "diagnostics_period_s": 0.0,
        "wait_for_device_timeout_s": -1.0,
        "reconnect_timeout_s": 6.0,
    }, "D435i USB driver contract changed after installed-camera admission")
    require(d435i["precision_observation"] == {
        "input_topic": "/forklift/perception/pallet_face_observation",
        "output_topic": "/forklift/perception/precision_geometry_observation",
        "expected_frame_id": "base_footprint",
        "source_timeout_s": 0.60,
        "target_admitted": True,
        "desired_face_longitudinal_m": -0.555,
        "desired_face_lateral_m": 0.0,
        "desired_face_yaw_rad": 0.0,
        "evidence_status": "field_accepted",
    }, "D435i typed precision-observation contract changed")
    require(abs((vehicle["geometry"]["fork_tip_x_m"] -
                 d435i["precision_observation"]["desired_face_longitudinal_m"]) -
                0.100) < 1.0e-9,
            "D435i final target must keep the fork tip 100 mm from the pallet face")
    require(d435i["pallet_detector"]["output_topic"] ==
            d435i["precision_observation"]["input_topic"],
            "D435i detector and precision adapter topics must join exactly")
    require(d435i["pallet_detector"]["output_frame_id"] ==
            d435i["precision_observation"]["expected_frame_id"],
            "D435i detector and precision adapter frames must join exactly")
    require(d435i["extrinsic_status"] ==
            "field_revalidated_for_precision_use",
            "D435i installed extrinsic admission changed")
    auxiliary = sensors["olei_near_field"]
    require(auxiliary["role"] == "near_field_safety_only",
            "OLEI must not become a localization/global-planning source")
    require(auxiliary["field_acceptance_accepted"] is True,
            "OLEI near-field acceptance record changed")
    require(auxiliary["udp_runtime"] == {
        "enabled": True,
        "poll_period_ms": 5,
        "max_datagrams_per_sensor_cycle": 8,
    }, "OLEI UDP runtime must remain enabled with reviewed receive bounds")
    require(auxiliary["protocol"] == {
        "model": "VBD1-10",
        "version": 2,
        "scan_frequency_rpm": 900,
        "scan_frequency_tolerance_rpm": 15,
        "points_per_scan": 1800,
        "distance_ratio": 1,
        "range_min_m": 0.20,
        "range_max_m": 10.0,
        "timestamp_mode": "uptime_ms",
    }, "OLEI VBD1-10 protocol contract changed")
    require({item["device_ip"] for item in auxiliary["sensors"]} ==
            {"192.168.0.16", "192.168.0.17", "192.168.0.18"},
            "OLEI device set changed")
    require({item["health_topic"] for item in auxiliary["sensors"]} == {
        "/forklift/olei/front_left/health",
        "/forklift/olei/front_right/health",
        "/forklift/olei/fork/health",
    }, "OLEI health topic set changed")
    require(len({item["destination_port"] for item in auxiliary["sensors"]}) == 3,
            "OLEI destination ports must be unique")

    require(mission["cycle"] == [4, 1, 2, 1, 3, 4], "mission cycle changed")
    navigation = mission["navigation"]
    require(type(navigation["nav2"]["planner_downsampling_factor"]) is int and
            navigation["nav2"]["planner_downsampling_factor"] in (1, 2),
            "Smac search profile must be 1 or 2")
    map_topic = navigation.get("map_topic")
    require(isinstance(map_topic, str) and re.fullmatch(
        r"/[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*", map_topic) is not None,
        "navigation map topic must be a non-root absolute ROS topic")
    keepout = navigation["keepout"]
    require(set(keepout) == {
        "enabled", "dds_transport", "state_topic", "mask_topic", "filter_info_topic",
        "status_topic", "state_timeout_s", "global_costmap_topic",
        "global_costmap_timeout_s", "station_1_polygon", "station_2_polygon",
        "station_3_polygon",
    }, "pallet keepout contains an unknown field")
    require(type(keepout["enabled"]) is bool,
            "pallet keepout enabled gate must be boolean")
    require(keepout["dds_transport"] == "udp",
            "pallet keepout must use the verified UDP transport")
    require((keepout["state_topic"], keepout["mask_topic"],
             keepout["filter_info_topic"], keepout["status_topic"],
             keepout["state_timeout_s"], keepout["global_costmap_topic"]) == (
        "/forklift/mission/keepout_state",
        "/forklift/navigation/keepout_mask",
        "/forklift/navigation/keepout_filter_info",
        "/forklift/navigation/keepout_status", 0.50,
        "/global_costmap/costmap_raw",
    ), "pallet keepout topic or lease contract changed")
    # This configurable receipt lease must accommodate native planning latency.
    # Its value belongs to mission.yaml, independently of the fixed topic names.
    map_lease = keepout["global_costmap_timeout_s"]
    require(type(map_lease) in (int, float) and math.isfinite(map_lease) and map_lease > 0,
            "pallet keepout global costmap lease must be positive finite seconds")
    require(len({
        map_topic, keepout["state_topic"], keepout["mask_topic"],
        keepout["filter_info_topic"], keepout["status_topic"],
        keepout["global_costmap_topic"],
    }) == 6, "map and pallet keepout topics must be distinct")

    def reviewed_polygon(value):
        return (isinstance(value, list) and len(value) >= 3 and
                all(isinstance(point, list) and len(point) == 2 and
                    all(type(coordinate) in (int, float) and
                        math.isfinite(coordinate) for coordinate in point)
                    for point in value))

    if keepout["enabled"]:
        require(reviewed_polygon(keepout["station_1_polygon"]) and
                reviewed_polygon(keepout["station_2_polygon"]) and
                reviewed_polygon(keepout["station_3_polygon"]),
                "enabled pallet keepout requires three reviewed map polygons")

        geometry = vehicle["geometry"]
        load = geometry["load_profile"]
        front_x = geometry["fork_tip_x_m"] + load["nominal_insertion_depth_m"]
        rear_x = front_x - load["insertion_length_m"]
        half_width = load["width_m"] / 2.0
        local = ((rear_x, -half_width), (rear_x, half_width),
                 (front_x, half_width), (front_x, -half_width))

        def derived_polygon(station):
            dock = mission["stations"][station]["dock_pose"]
            cosine = math.cos(dock["yaw"])
            sine = math.sin(dock["yaw"])
            return [[dock["x"] + cosine * x - sine * y,
                     dock["y"] + sine * x + cosine * y]
                    for x, y in local]

        for station, key in (("station_1", "station_1_polygon"),
                             ("station_2", "station_2_polygon"),
                             ("station_3", "station_3_polygon")):
            expected = derived_polygon(station)
            configured = keepout[key]
            require(len(configured) == 4 and all(
                abs(actual[0] - wanted[0]) <= 1.0e-6 and
                abs(actual[1] - wanted[1]) <= 1.0e-6
                for actual, wanted in zip(configured, expected)),
                f"{key} must be derived from {station}.dock_pose and vehicle geometry")
    else:
        require(keepout["station_1_polygon"] is None and
                keepout["station_2_polygon"] is None and
                keepout["station_3_polygon"] is None,
                "disabled pallet keepout polygons must remain null")
    require(mission["runtime"] == {
        "snapshot_path":
            "/home/jetson/forklift_ws_v2/runtime/mission_snapshot.yaml",
        "operator_confirmation_service":
            "/forklift/mission/confirm_step"},
            "mission runtime state contract changed")
    bringup = mission["bringup_runtime"]
    require(bringup["enabled"] is True,
            "bringup coordinator production enable changed")
    require(bringup == {
        "enabled": True,
        "authoritative_topology_accepted": True,
        "diagnostics_field_acceptance_accepted": True,
        "safety_field_acceptance_accepted": True,
        "docking_field_acceptance_accepted": True,
        "mission_field_acceptance_accepted": True,
        "readiness_topic": "/forklift/bringup/readiness",
        "live_test_envelope_topic": "/forklift/bringup/live_test_envelope",
        "status_topic": "/forklift/bringup/status",
        "tick_period_s": 0.05,
        "evidence_timeout_s": 0.75,
        "envelope_timeout_s": 0.50,
        "lifecycle_response_timeout_s": 2.00,
        "parking_hold_publish_period_s": 0.10,
        "lifecycle_change_state_services": {
            "diagnostics": "/forklift_runtime_diagnostics/change_state",
            "localization": "/forklift_localization_runtime/change_state",
            "safety": "/forklift_near_field_safety/change_state",
            "navigation": "/forklift_navigation_runtime/change_state",
            "docking": "/forklift_docking_module/change_state",
            "mission": "/forklift_mission/change_state",
        },
    }, "bringup coordinator endpoint or lease contract changed")
    require(mission["failure_policy"]["operational_hold_exits_process"] is False,
            "operational holds must keep the process alive")
    require(mission["acceptance"]["pickup"]["heading_limit_exclusive"] is True,
            "pickup heading limit must remain exclusive")

    for key in ("localization_state", "navigation_yaml", "navigation_image"):
        entry = manifest[key]
        path = ROOT / "maps/active" / entry["file"]
        require(path.is_file(), f"missing active map asset: {path.name}")
        require(digest(path) == entry["sha256"],
                f"map hash mismatch: {path.name}")

    print("PASS: V2 configuration, map, and offline safety declarations are consistent")
    print("SAFE: no ROS, CAN, network socket, or vehicle output was opened")
    return 0


if __name__ == "__main__":
    try:
        raise SystemExit(main())
    except (KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        raise SystemExit(1)
