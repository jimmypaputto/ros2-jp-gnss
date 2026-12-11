# Jimmy Paputto 2026
# Spectrum of every RF block (UBX-MON-SPAN). The receiver refreshes it about
# once per second, whatever the measurement rate, and the node publishes it
# only when it changes.

# header.frame_id is the antenna TF frame (frame_id in the node config).
std_msgs/Header header

RfBlockSpectrum[] blocks
