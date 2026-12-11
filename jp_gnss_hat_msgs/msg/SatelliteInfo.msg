# Jimmy Paputto 2026
# Single satellite information

uint8 GNSS_ID_GPS     = 0
uint8 GNSS_ID_SBAS    = 1
uint8 GNSS_ID_GALILEO = 2
uint8 GNSS_ID_BEIDOU  = 3
uint8 GNSS_ID_IMES    = 4
uint8 GNSS_ID_QZSS    = 5
uint8 GNSS_ID_GLONASS = 6

uint8 QUALITY_NO_SIGNAL                         = 0
uint8 QUALITY_SEARCHING                         = 1
uint8 QUALITY_SIGNAL_ACQUIRED                   = 2
uint8 QUALITY_SIGNAL_DETECTED_BUT_UNUSABLE      = 3
uint8 QUALITY_CODE_LOCKED_AND_TIME_SYNCHRONIZED = 4
uint8 QUALITY_CODE_AND_CARRIER_LOCKED_1         = 5
uint8 QUALITY_CODE_AND_CARRIER_LOCKED_2         = 6
uint8 QUALITY_CODE_AND_CARRIER_LOCKED_3         = 7

uint8 gnss_id        # GNSS_ID_*
uint8 sv_id          # Satellite vehicle ID
uint8 cno            # Carrier-to-noise ratio (dBHz)
int8  elevation      # degrees
int16 azimuth        # degrees
uint8 quality        # QUALITY_*
bool  used_in_fix
bool  healthy
bool  diff_corr      # Differential correction available
bool  eph_avail      # Ephemeris available
bool  alm_avail      # Almanac available
