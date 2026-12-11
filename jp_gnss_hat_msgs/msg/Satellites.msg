# Jimmy Paputto 2026
# Satellites seen by the receiver (UBX-NAV-SAT), one message per navigation
# epoch, at the measurement rate of the node

# header.frame_id is the antenna TF frame (frame_id in the node config).
std_msgs/Header header

SatelliteInfo[] satellites
