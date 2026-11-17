from pathlib import Path
import os


SOURCE_DIR = Path(
    os.environ.get("TJY_NAVIGATION_SOURCE_DIR", Path(__file__).resolve().parents[1])
)


def test_navigation_intent_executable_is_installed_but_not_autostarted():
    cmake = (SOURCE_DIR / "CMakeLists.txt").read_text(encoding="utf-8")
    main = (SOURCE_DIR / "src" / "twist_intent_node_main.cpp").read_text(
        encoding="utf-8"
    )

    assert "add_executable(forklift_navigation_intent_node" in cmake
    assert "src/twist_intent_node_main.cpp" in cmake
    install_block = cmake[cmake.index("install(TARGETS\n  forklift_control_odometry_node") :]
    assert "forklift_navigation_intent_node" in install_block
    assert "forklift_navigation_runtime_node" in install_block
    assert "TwistIntentLifecycleNode" in main
    assert "config/vehicle.yaml" in main
    assert "config/sensors.yaml" in main
    assert "config/mission.yaml" in main

    # The entry point may construct and spin an unconfigured lifecycle node,
    # but it must not perform a lifecycle transition or acquire vehicle I/O.
    for forbidden in (
        "trigger_transition",
        "TRANSITION_CONFIGURE",
        "TRANSITION_ACTIVATE",
        "try_open_linux_can_owner_runtime",
        "SocketCAN",
        "socketcan",
    ):
        assert forbidden not in main


def test_c32_callback_exception_latches_park_without_retrying_failed_publication():
    source = (SOURCE_DIR / "src/twist_intent_lifecycle_node.cpp").read_text(encoding="utf-8")
    callback = source.split("void TwistIntentLifecycleNode::c32_scan_callback(", 1)[1]
    callback = callback.split("void TwistIntentLifecycleNode::keepout_status_callback(", 1)[0]
    exception_handler = callback.split("} catch (...) {", 1)[1]
    assert "latch_runtime_fault_locked" in exception_handler
    assert "publish_locked" not in exception_handler
