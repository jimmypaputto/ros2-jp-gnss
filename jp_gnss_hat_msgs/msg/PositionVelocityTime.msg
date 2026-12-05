# Jimmy Paputto 2026

uint32 itow              # GPS time of week of the navigation epoch (ms)

# Fix information
uint8 fix_quality        # 0=Invalid, 1=GPS 2D/3D, 2=DGNSS, 3=PPS, 4=FixedRTK, 5=FloatRTK, 6=DeadReckoning
uint8 fix_status         # 0=Void, 1=Active
uint8 fix_type           # 0=NoFix, 1=DeadReckoningOnly, 2=2D, 3=3D, 4=GnssWithDR, 5=TimeOnly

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

# Age of the RTK corrections used in the solution; 0 on HATs other than RTK
uint8 last_correction_age  # 0=none, 1=<1s, 2=1-2s, 3=2-5s, 4=5-10s, 5=10-15s, 6=15-20s, 7=20-30s, 8=30-45s, 9=45-60s, 10=60-90s, 11=90-120s, 12=>=120s

# Satellites
uint8 satellites_used_in_fix  # used in the navigation solution (numSV), not the
                              # visible ones: those are Navigation.satellites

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
