cmake_minimum_required(VERSION 3.8)
project(tjy_forklift_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PrecisionDock.action"
  "action/RetreatClear.action"
  "action/SetForkHeight.action"
  "action/StationPivot.action"
  "action/TransferLoad.action"
  "msg/LoadSupportFeedback.msg"
  "msg/DockingObservation.msg"
  "msg/DockingTransferStatus.msg"
  "msg/BoundPrecisionGeometry.msg"
  "msg/H30SensorHealth.msg"
  "msg/PrecisionGeometryObservation.msg"
  "msg/MissionLoadState.msg"
  "msg/MissionKeepoutState.msg"
  "msg/NavigationKeepoutStatus.msg"
  "msg/NavigationOdometryStatus.msg"
  "msg/OleiSensorHealth.msg"
  "msg/PalletFaceObservation.msg"
  "msg/PalletTargetEvidence.msg"
  "msg/ParkingHoldRequest.msg"
  "msg/AuthorityLeaseRequest.msg"
  "msg/AuthorityLeaseGrant.msg"
  "msg/BringupReadiness.msg"
  "msg/BringupStatus.msg"
  "msg/ControlAuthority.msg"
  "msg/HardwareFeedback.msg"
  "msg/LocalizationQuality.msg"
  "msg/SafetyGate.msg"
  "msg/SafetyContext.msg"
  "msg/SafetyStop.msg"
  "msg/VehicleIntent.msg"
  "msg/LiveTestEnvelope.msg"
  "srv/ConfirmMissionStep.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs std_msgs
)

ament_package()
