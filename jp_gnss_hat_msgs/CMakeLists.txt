cmake_minimum_required(VERSION 3.11)
project(jp_gnss_hat_msgs)

# Messages and services of the jp_gnss_hat node. A separate package so that other
# machines can use the topics and services without building the driver and gnsshat.

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/Geofence.msg"
    "msg/PositionVelocityTime.msg"
    "msg/DilutionOverPrecision.msg"
    "msg/SatelliteInfo.msg"
    "msg/Satellites.msg"
    "msg/RfBlock.msg"
    "msg/RfBlockSpectrum.msg"
    "msg/RfSpectrum.msg"
    "msg/GeofencingNav.msg"
    "msg/Navigation.msg"
    "msg/Rtcm3Frame.msg"
    "msg/RtkCorrections.msg"
    "msg/NavigationFilters.msg"
    "msg/Constellations.msg"
    "msg/GnssConfig.msg"
    "srv/GetGeofencingCfg.srv"
    "srv/GetGnssConfig.srv"
    "srv/SetGnssConfig.srv"
    "srv/SetNodeId.srv"
    DEPENDENCIES std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
