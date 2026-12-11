# Jimmy Paputto 2026
# Complete GNSS HAT configuration

uint8 DYNAMIC_MODEL_PORTABLE    = 0
uint8 DYNAMIC_MODEL_STATIONARY  = 2
uint8 DYNAMIC_MODEL_PEDESTRIAN  = 3
uint8 DYNAMIC_MODEL_AUTOMOTIVE  = 4
uint8 DYNAMIC_MODEL_SEA         = 5
uint8 DYNAMIC_MODEL_AIRBORNE_1G = 6
uint8 DYNAMIC_MODEL_AIRBORNE_2G = 7
uint8 DYNAMIC_MODEL_AIRBORNE_4G = 8
uint8 DYNAMIC_MODEL_WRIST       = 9
uint8 DYNAMIC_MODEL_BIKE        = 10
uint8 DYNAMIC_MODEL_MOWER       = 11
uint8 DYNAMIC_MODEL_ESCOOTER    = 12

uint16 measurement_rate_hz
uint8 dynamic_model                   # DYNAMIC_MODEL_*
bool publish_standard_topics
bool save_to_flash

# Timepulse
uint8 TIMEPULSE_POLARITY_FALLING_EDGE = 0
uint8 TIMEPULSE_POLARITY_RISING_EDGE  = 1

bool timepulse_active
uint32 timepulse_frequency
float32 timepulse_pulse_width
bool timepulse_has_no_fix_pulse
uint32 timepulse_no_fix_frequency
float32 timepulse_no_fix_pulse_width
uint8 timepulse_polarity              # TIMEPULSE_POLARITY_*

# Geofencing
uint8 GEOFENCING_CONFIDENCE_LEVEL_NONE    = 0
uint8 GEOFENCING_CONFIDENCE_LEVEL_68      = 1   # 68%
uint8 GEOFENCING_CONFIDENCE_LEVEL_95      = 2   # 95%
uint8 GEOFENCING_CONFIDENCE_LEVEL_99_7    = 3   # 99.7%
uint8 GEOFENCING_CONFIDENCE_LEVEL_99_99   = 4   # 99.99%
uint8 GEOFENCING_CONFIDENCE_LEVEL_99_9999 = 5   # 99.9999%

uint8 GEOFENCING_PIO_PIN_POLARITY_LOW_MEANS_INSIDE  = 0
uint8 GEOFENCING_PIO_PIN_POLARITY_LOW_MEANS_OUTSIDE = 1

bool geofencing_enabled
uint8 geofencing_confidence_level     # GEOFENCING_CONFIDENCE_LEVEL_*
bool geofencing_has_pio_pin_polarity
uint8 geofencing_pio_pin_polarity     # GEOFENCING_PIO_PIN_POLARITY_*
Geofence[] geofences

# RTK
uint8 RTK_MODE_BASE  = 0
uint8 RTK_MODE_ROVER = 1

uint8 RTK_BASE_TYPE_SURVEY_IN  = 0
uint8 RTK_BASE_TYPE_FIXED_ECEF = 1
uint8 RTK_BASE_TYPE_FIXED_LLA  = 2

uint8 RTK_CORRECTIONS_FULL = 0        # MSM7
uint8 RTK_CORRECTIONS_TINY = 1        # MSM4

bool rtk_enabled
uint8 rtk_mode                        # RTK_MODE_*
uint8 rtk_base_type                   # RTK_BASE_TYPE_*
uint32 rtk_min_observation_time_s
float64 rtk_required_accuracy_m
float64 rtk_ecef_x_m
float64 rtk_ecef_y_m
float64 rtk_ecef_z_m
float64 rtk_lla_latitude_deg
float64 rtk_lla_longitude_deg
float64 rtk_lla_height_m
float64 rtk_position_accuracy_m
uint8 rtk_corrections                 # base only: RTK_CORRECTIONS_*

# Navigation filters (all has_* false = receiver defaults)
NavigationFilters navigation_filters

# Constellations (has_constellations false = all the systems of the HAT)
bool has_constellations
Constellations constellations
