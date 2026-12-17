# ROS publish call boundaries. System clock brackets the DDS source timestamp.
# Steady clock is used for durations on the same host.
uint64 sequence
int64 publish_begin_steady_ns
int64 publish_end_steady_ns
int64 publish_begin_system_ns
int64 publish_end_system_ns
