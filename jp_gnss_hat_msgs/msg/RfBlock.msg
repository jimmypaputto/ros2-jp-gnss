# Jimmy Paputto 2026

uint8 GNSS_BAND_UNKNOWN  = 0
uint8 GNSS_BAND_L1       = 1
uint8 GNSS_BAND_L2       = 2
uint8 GNSS_BAND_L3       = 3
uint8 GNSS_BAND_L5       = 4
uint8 GNSS_BAND_L2_OR_L5 = 241

uint8 JAMMING_STATE_UNKNOWN  = 0
uint8 JAMMING_STATE_OK       = 1   # no significant jamming
uint8 JAMMING_STATE_WARNING  = 2   # interference visible, fix OK
uint8 JAMMING_STATE_CRITICAL = 3   # interference visible, no fix

uint8 ANTENNA_STATUS_INIT      = 0
uint8 ANTENNA_STATUS_DONT_KNOW = 1
uint8 ANTENNA_STATUS_OK        = 2
uint8 ANTENNA_STATUS_SHORT     = 3
uint8 ANTENNA_STATUS_OPEN      = 4

uint8 ANTENNA_POWER_OFF       = 0
uint8 ANTENNA_POWER_ON        = 1
uint8 ANTENNA_POWER_DONT_KNOW = 2

uint8 band               # RF block index (0=first, 1=second); see gnss_band for the band
uint8 gnss_band          # GNSS_BAND_*
uint8 jamming_state      # JAMMING_STATE_*
uint8 antenna_status     # ANTENNA_STATUS_*
uint8 antenna_power      # ANTENNA_POWER_*
uint32 post_status
uint16 noise_per_ms
float32 agc_monitor
float32 cw_interference_suppression_level
int8  ofs_i
uint8 mag_i
int8  ofs_q
uint8 mag_q
