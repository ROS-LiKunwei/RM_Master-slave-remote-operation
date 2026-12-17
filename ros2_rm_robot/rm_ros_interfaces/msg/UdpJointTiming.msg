# One SDK UDP callback. Entry time is a host timestamp, not a controller or NIC timestamp.
# Position is in radians. Speed retains the raw SDK value for this version.
uint64 sequence
int64 callback_steady_ns
int64 publish_steady_ns
int32 sdk_parse_result
bool joint_speed_requested
uint8 dof
float64[7] position_rad
float32[7] joint_speed_sdk_raw
