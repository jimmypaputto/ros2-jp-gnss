# Jimmy Paputto 2026
# Complete GNSS navigation message

# header.frame_id is the antenna TF frame (frame_id in the node config).
std_msgs/Header header

# HAT variant: "L1 GNSS HAT", "L1/L5 GNSS RTK HAT" or "L1/L5 GNSS TIME HAT"
string hat_name

PositionVelocityTime pvt
DilutionOverPrecision dop
GeofencingNav geofencing
RfBlock[] rf_blocks
SatelliteInfo[] satellites

# The receiver refreshes the spectrum about once per second, so it is set
# only in the first message after it changes and left empty otherwise.
RfBlockSpectrum[] rf_spectrum
