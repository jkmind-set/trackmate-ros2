# Flat primitive fields only (Humble <-> Jazzy CDR compatible)
# Published by Jetson arm node at 10 Hz; Pi 5 marks UNKNOWN after 500 ms timeout

uint8 STATE_UNKNOWN = 0
uint8 STATE_STOWED = 1
uint8 STATE_HOLD = 2
uint8 STATE_MOVING = 3
uint8 STATE_TORQUE_OFF = 4
uint8 STATE_FAULT = 5

uint8 FAULT_NONE = 0
uint8 FAULT_OVER_CURRENT = 1
uint8 FAULT_THERMAL = 2
uint8 FAULT_GRIPPER_OVERLOAD = 3
uint8 FAULT_COMM_TIMEOUT = 4

uint64 seq
int64 mono_ns
uint8 arm_state
bool gripper_empty
bool estop_latched
float64[6] joint_positions
uint8 fault_code
string fault_reason
bool carry_ready
bool drop_detected
