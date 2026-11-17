# Typed field/readiness evidence for exactly one Phase 8 dependency module.
uint8 MODULE_DIAGNOSTICS=0
uint8 MODULE_SENSORS=1
uint8 MODULE_HARDWARE_OWNER=2
uint8 MODULE_LOCALIZATION=3
uint8 MODULE_SAFETY=4
uint8 MODULE_NAVIGATION=5
uint8 MODULE_DOCKING=6
uint8 MODULE_MISSION=7

uint8 GATE_MISSING=0
uint8 GATE_OFFLINE_ACCEPTED=1
uint8 GATE_FIELD_ACCEPTED=2

uint8 STATE_UNKNOWN=0
uint8 STATE_UNCONFIGURED=1
uint8 STATE_INACTIVE=2
uint8 STATE_ACTIVE=3
uint8 STATE_FAULT=4

std_msgs/Header header
uint8 module
uint8 gate_level
uint8 runtime_state
bool healthy
bool hold_heartbeat_confirmed
bool feedback_fresh
uint64 evidence_revision
