# Flat primitive fields only (Humble <-> Jazzy CDR compatible)
# QoS: Best-Effort, Volatile, Keep Last (depth=1), 10 Hz, 300 ms TTL

uint8 MODE_IDLE = 0
uint8 MODE_DRIVE = 1
uint8 MODE_MANIPULATE = 2
uint8 MODE_ESTOP = 3

string boot_id
uint64 seq
int64 mono_ns
uint8 mode
bool arm_permitted
bool estop_active
bool estop_torque_off
uint32 lease_ttl_ms
bool carry_mode
