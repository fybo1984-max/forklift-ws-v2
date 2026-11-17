"""最小生产链：成熟感知/定位/Nav2 + 近场Safety + 唯一CAN Owner。

旧Mission、八模块readiness、bringup coordinator和Diagnostics聚合器不进入本图。
当前简单任务发送当前位置到1号托盘外侧转向点的NavigateToPose目标，成功后
直接复用现有StationPivot控制器完成约90°转向并回中舵轮。
"""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    EmitEvent,
    IncludeLaunchDescription,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node


_REQUIRED_PACKAGES = (
    "cartographer_ros",
    "lslidar_driver",
    "lslidar_msgs",
    "nav2_behavior_tree",
    "nav2_behaviors",
    "nav2_bt_navigator",
    "nav2_controller",
    "nav2_lifecycle_manager",
    "nav2_map_server",
    "nav2_planner",
    "nav2_regulated_pure_pursuit_controller",
    "nav2_smac_planner",
    "nav2_velocity_smoother",
    "pointcloud_to_laserscan",
    "realsense2_camera",
    "realsense2_camera_msgs",
)


def _require_dependencies():
    missing = []
    for package in _REQUIRED_PACKAGES:
        try:
            get_package_share_directory(package)
        except Exception:
            missing.append(package)
    if missing:
        raise RuntimeError("最小生产链依赖缺失: " + ", ".join(missing))


def _include(package, launch_file, arguments=None):
    source = Path(get_package_share_directory(package)) / "launch" / launch_file
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(source)),
        launch_arguments=(arguments or {}).items(),
    )


def _on_owner_exit(_event, context):
    # Owner exit ends the graph. During maintenance shutdown this event arrives
    # after ROS cleanup has begun, so emitting Shutdown again would run the
    # standard ROS adapter cleanup twice and interrupt orderly child cleanup.
    if context.is_shutdown:
        return []
    return [EmitEvent(event=Shutdown(reason="唯一CAN Owner已退出"))]


def _launch_setup(context):
    _require_dependencies()
    envelope = Path(LaunchConfiguration("envelope_record").perform(context).strip())
    if not envelope.is_absolute() or not envelope.is_file():
        raise RuntimeError("envelope_record必须是已存在的绝对路径文件")

    owner = Node(
        package="tjy_forklift_bringup",
        executable="forklift_minimal_motion_runtime",
        output="screen",
        arguments=[str(envelope)],
    )
    nodes = [
        Node(
            package="tjy_forklift_sensors",
            executable="tjy_static_tf_publisher",
            name="forklift_static_tf_publisher",
            output="screen",
        ),
        LifecycleNode(
            namespace="",
            package="tjy_forklift_sensors",
            executable="forklift_h30_serial_node",
            name="forklift_h30_serial",
            output="screen",
        ),
        Node(
            package="tjy_forklift_sensors",
            executable="tjy_h30_imu_conditioner",
            name="forklift_h30_imu_conditioner",
            output="screen",
        ),
        _include("tjy_forklift_sensors", "c32_driver.launch.py"),
        _include("tjy_forklift_sensors", "c32_scan_pipeline.launch.py"),
        # D435i独立启动和激活。它只在Pivot完成后被任务执行器消费，
        # 相机故障不会改变主生命周期管理器中的Nav2/Pivot状态。
        _include("tjy_forklift_sensors", "d435i_perception_pipeline.launch.py",
                 {"activate_perception": "true"}),
        LifecycleNode(
            namespace="",
            package="tjy_forklift_sensors",
            executable="forklift_olei_udp_node",
            name="forklift_olei_udp",
            output="screen",
        ),
        owner,
        # Owner是唯一车辆输出进程。它若退出，剩余感知/Nav2节点没有继续
        # 单独运行的意义；结束同一launch即可，不引入第二套运行门禁。
        RegisterEventHandler(
            OnProcessExit(
                target_action=owner,
                on_exit=_on_owner_exit,
            )
        ),
        _include(
            "tjy_forklift_localization",
            "frozen_map_localization.launch.py",
            {
                "start_localization": "true",
                "autostart_quality": "false",
                "orchestrate_children": "true",
                "initial_pose_source": LaunchConfiguration("initial_pose_source"),
                "initial_pose_x": LaunchConfiguration("initial_pose_x"),
                "initial_pose_y": LaunchConfiguration("initial_pose_y"),
                "initial_pose_yaw": LaunchConfiguration("initial_pose_yaw"),
            },
        ),
        LifecycleNode(
            namespace="",
            package="tjy_forklift_safety",
            executable="forklift_near_field_safety_node",
            name="forklift_near_field_safety",
            output="screen",
        ),
        _include(
            "tjy_forklift_navigation",
            "navigation_runtime.launch.py",
            {
                "start_navigation": "true",
                "autostart": "false",
                "orchestrate_children": "true",
            },
        ),
        Node(
            package="nav2_lifecycle_manager",
            executable="lifecycle_manager",
            name="minimal_runtime_lifecycle_manager",
            output="screen",
            # Native service clients use the verified UDP path. A lost SHM
            # configure reply otherwise strands already-configured nodes.
            additional_env={"FASTRTPS_DEFAULT_PROFILES_FILE": str(
                Path(get_package_share_directory("tjy_forklift_config")) /
                "config" / "control_udp_transport.xml")},
            parameters=[{
                "autostart": True,
                "bond_timeout": 0.0,
                "node_names": [
                    "forklift_can_owner",
                    "forklift_h30_serial",
                    "forklift_olei_udp",
                    "forklift_localization_runtime",
                    "forklift_localization_quality",
                    "forklift_near_field_safety",
                    "forklift_navigation_runtime",
                ],
            }],
        ),
    ]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            "envelope_record",
            description="本次有人值守现场测试记录的绝对路径",
        ),
        DeclareLaunchArgument(
            "initial_pose_source",
            description="本次已确认的定位起点：station_4或explicit",
        ),
        DeclareLaunchArgument("initial_pose_x", default_value=""),
        DeclareLaunchArgument("initial_pose_y", default_value=""),
        DeclareLaunchArgument("initial_pose_yaw", default_value=""),
        OpaqueFunction(function=_launch_setup),
    ])
