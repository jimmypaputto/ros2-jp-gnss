# Jimmy Paputto 2026
# Geofencing navigation status

uint8 GEOFENCING_STATUS_NOT_AVAILABLE = 0
uint8 GEOFENCING_STATUS_ACTIVE        = 1

# combined_state and geofences_status
uint8 STATE_UNKNOWN = 0
uint8 STATE_INSIDE  = 1
uint8 STATE_OUTSIDE = 2

uint32 itow                  # GPS time of week (ms)
uint8  geofencing_status     # GEOFENCING_STATUS_*
uint8  number_of_geofences
uint8  combined_state        # STATE_*
uint8[4] geofences_status    # per-fence STATE_*
