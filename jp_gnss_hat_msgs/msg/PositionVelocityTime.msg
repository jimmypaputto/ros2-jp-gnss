# Jimmy Paputto 2026

uint8 FIX_QUALITY_INVALID        = 0
uint8 FIX_QUALITY_GPS            = 1   # GPS 2D/3D fix
uint8 FIX_QUALITY_DGNSS          = 2
uint8 FIX_QUALITY_PPS            = 3
uint8 FIX_QUALITY_FIXED_RTK      = 4
uint8 FIX_QUALITY_FLOAT_RTK      = 5
uint8 FIX_QUALITY_DEAD_RECKONING = 6

uint8 FIX_STATUS_VOID   = 0
uint8 FIX_STATUS_ACTIVE = 1

uint8 FIX_TYPE_NO_FIX                   = 0
uint8 FIX_TYPE_DEAD_RECKONING_ONLY      = 1
uint8 FIX_TYPE_2D                       = 2
uint8 FIX_TYPE_3D                       = 3
uint8 FIX_TYPE_GNSS_WITH_DEAD_RECKONING = 4
uint8 FIX_TYPE_TIME_ONLY                = 5

uint8 LAST_CORRECTION_AGE_NOT_AVAILABLE = 0   # no corrections
uint8 LAST_CORRECTION_AGE_UNDER_1S      = 1
uint8 LAST_CORRECTION_AGE_1_TO_2S       = 2
uint8 LAST_CORRECTION_AGE_2_TO_5S       = 3
uint8 LAST_CORRECTION_AGE_5_TO_10S      = 4
uint8 LAST_CORRECTION_AGE_10_TO_15S     = 5
uint8 LAST_CORRECTION_AGE_15_TO_20S     = 6
uint8 LAST_CORRECTION_AGE_20_TO_30S     = 7
uint8 LAST_CORRECTION_AGE_30_TO_45S     = 8
uint8 LAST_CORRECTION_AGE_45_TO_60S     = 9
uint8 LAST_CORRECTION_AGE_60_TO_90S     = 10
uint8 LAST_CORRECTION_AGE_90_TO_120S    = 11
uint8 LAST_CORRECTION_AGE_AT_LEAST_120S = 12

uint32 itow              # GPS time of week of the navigation epoch (ms)

# Fix information
uint8 fix_quality        # FIX_QUALITY_*
uint8 fix_status         # FIX_STATUS_*
uint8 fix_type           # FIX_TYPE_*

# Position
float64 latitude         # degrees
float64 longitude        # degrees
float64 altitude         # meters above ellipsoid
float64 altitude_msl     # meters above mean sea level

# Velocity
float32 velocity_north     # m/s, NED
float32 velocity_east      # m/s, NED
float32 velocity_down      # m/s, NED
float32 speed_over_ground  # m/s
float32 speed_accuracy     # m/s
float32 heading            # degrees
float32 heading_accuracy   # degrees

# Accuracy
float32 horizontal_accuracy  # m
float32 vertical_accuracy    # m

# Age of the RTK corrections used in the solution
uint8 last_correction_age  # LAST_CORRECTION_AGE_*

# Satellites
uint8 satellites_used_in_fix

# UTC Time
uint8  utc_hours
uint8  utc_minutes
uint8  utc_seconds       # 0-60
int32  utc_nano          # ns, signed: the epoch is hh:mm:ss + utc_nano
bool   utc_valid
int32  utc_accuracy      # ns

# Date
uint8  date_day
uint8  date_month
uint16 date_year
bool   date_valid
