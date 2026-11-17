# Receive-only H30 serial health. header is publication time and source_stamp
# is the host receive time of the most recent decoded sample. A health heartbeat
# never renews sample_valid or the source lease.
uint8 STATE_DISABLED=0
uint8 STATE_INACTIVE=1
uint8 STATE_SYNCHRONIZING=2
uint8 STATE_READY=3
uint8 STATE_STALE=4
uint8 STATE_FAULT=5

uint16 REASON_NONE=0
uint16 REASON_DISABLED=1
uint16 REASON_LIFECYCLE_INACTIVE=2
uint16 REASON_SERIAL_OPEN_FAILED=3
uint16 REASON_SERIAL_IO=4
uint16 REASON_SOURCE_STALE=5
uint16 REASON_RECEIVE_CLOCK=6
uint16 REASON_RUNTIME_EXCEPTION=7
uint16 REASON_BUFFER_OVERFLOW=32
uint16 REASON_CHECKSUM=33
uint16 REASON_PAYLOAD=34
uint16 REASON_REQUIRED_MEASUREMENT=35
uint16 REASON_TID=36
uint16 REASON_REVISION_EXHAUSTED=37

std_msgs/Header header
builtin_interfaces/Time source_stamp
string frame_id
string serial_port
uint32 baud_rate
float64 expected_rate_hz
uint8 state
uint16 reason
bool serial_open
bool sample_valid
bool fault_latched
uint64 bytes_received
uint64 frames_received
uint64 frames_rejected
uint64 samples_published
uint64 sample_revision
uint64 health_revision
uint16 last_tid
string detail
