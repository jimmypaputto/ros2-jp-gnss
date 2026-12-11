/*
 * Jimmy Paputto 2026
 */

#include "Converter.hpp"

#include <algorithm>
#include <chrono>
#include <utility>


namespace JimmyPaputto
{

Converter::Converter(std::string hatName, std::string frameId,
    rclcpp::Clock::SharedPtr clock)
:   hatName_(std::move(hatName)),
    frameId_(std::move(frameId)),
    clock_(std::move(clock))
{
}

std_msgs::msg::Header Converter::makeHeader() const
{
    std_msgs::msg::Header header;
    header.stamp = clock_->now();
    header.frame_id = frameId_;
    return header;
}

jp_gnss_hat_msgs::msg::PositionVelocityTime Converter::toPvt(
    const PositionVelocityTime& pvt)
{
    jp_gnss_hat_msgs::msg::PositionVelocityTime msg;

    msg.itow = pvt.iTOW;

    msg.fix_quality = static_cast<uint8_t>(pvt.fixQuality);
    msg.fix_status  = static_cast<uint8_t>(pvt.fixStatus);
    msg.fix_type    = static_cast<uint8_t>(pvt.fixType);

    msg.latitude  = pvt.latitude;
    msg.longitude = pvt.longitude;
    msg.altitude  = pvt.altitude;
    msg.altitude_msl = pvt.altitudeMSL;

    msg.velocity_north    = pvt.velocityNorth;
    msg.velocity_east     = pvt.velocityEast;
    msg.velocity_down     = pvt.velocityDown;
    msg.speed_over_ground = pvt.speedOverGround;
    msg.speed_accuracy    = pvt.speedAccuracy;
    msg.heading           = pvt.heading;
    msg.heading_accuracy  = pvt.headingAccuracy;

    msg.horizontal_accuracy = pvt.horizontalAccuracy;
    msg.vertical_accuracy   = pvt.verticalAccuracy;

    msg.last_correction_age = static_cast<uint8_t>(pvt.lastCorrectionAge);

    msg.satellites_used_in_fix = pvt.satellitesUsedInFix;

    msg.utc_hours    = pvt.utc.hh;
    msg.utc_minutes  = pvt.utc.mm;
    msg.utc_seconds  = pvt.utc.ss;
    msg.utc_nano     = pvt.utc.nano;
    msg.utc_valid    = pvt.utc.valid;
    msg.utc_accuracy = pvt.utc.accuracy;

    msg.date_day   = pvt.date.day;
    msg.date_month = pvt.date.month;
    msg.date_year  = pvt.date.year;
    msg.date_valid = pvt.date.valid;

    return msg;
}

jp_gnss_hat_msgs::msg::DilutionOverPrecision Converter::toDop(
    const DilutionOverPrecision& dop)
{
    jp_gnss_hat_msgs::msg::DilutionOverPrecision msg;

    msg.itow       = dop.iTOW;
    msg.geometric  = dop.geometric;
    msg.position   = dop.position;
    msg.time       = dop.time;
    msg.vertical   = dop.vertical;
    msg.horizontal = dop.horizontal;
    msg.northing   = dop.northing;
    msg.easting    = dop.easting;

    return msg;
}

jp_gnss_hat_msgs::msg::GeofencingNav Converter::toGeofencingNav(
    const Geofencing& geofencing)
{
    jp_gnss_hat_msgs::msg::GeofencingNav msg;

    msg.itow = geofencing.nav.iTOW;
    msg.geofencing_status = static_cast<uint8_t>(
        geofencing.nav.geofencingStatus);
    msg.number_of_geofences = geofencing.nav.numberOfGeofences;
    msg.combined_state = static_cast<uint8_t>(geofencing.nav.combinedState);
    for (size_t i = 0; i < 4; ++i)
        msg.geofences_status[i] = static_cast<uint8_t>(
            geofencing.nav.geofencesStatus[i]);

    return msg;
}

jp_gnss_hat_msgs::msg::RfBlock Converter::toRfBlock(const RfBlock& rfBlock)
{
    jp_gnss_hat_msgs::msg::RfBlock msg;

    msg.band           = rfBlock.id;
    msg.gnss_band      = static_cast<uint8_t>(rfBlock.gnssBand);
    msg.jamming_state  = static_cast<uint8_t>(rfBlock.jammingState);
    msg.antenna_status = static_cast<uint8_t>(rfBlock.antennaStatus);
    msg.antenna_power  = static_cast<uint8_t>(rfBlock.antennaPower);
    msg.post_status    = rfBlock.postStatus;
    msg.noise_per_ms   = rfBlock.noisePerMS;
    msg.agc_monitor    = rfBlock.agcMonitor;
    msg.cw_interference_suppression_level =
        rfBlock.cwInterferenceSuppressionLevel;
    msg.ofs_i = rfBlock.ofsI;
    msg.mag_i = rfBlock.magI;
    msg.ofs_q = rfBlock.ofsQ;
    msg.mag_q = rfBlock.magQ;

    return msg;
}

jp_gnss_hat_msgs::msg::SatelliteInfo Converter::toSatelliteInfo(
    const SatelliteInfo& sat)
{
    jp_gnss_hat_msgs::msg::SatelliteInfo msg;

    msg.gnss_id     = static_cast<uint8_t>(sat.gnssId);
    msg.sv_id       = sat.svId;
    msg.cno         = sat.cno;
    msg.elevation   = sat.elevation;
    msg.azimuth     = sat.azimuth;
    msg.quality     = static_cast<uint8_t>(sat.quality);
    msg.used_in_fix = sat.usedInFix;
    msg.healthy     = sat.healthy;
    msg.diff_corr   = sat.diffCorr;
    msg.eph_avail   = sat.ephAvail;
    msg.alm_avail   = sat.almAvail;

    return msg;
}

jp_gnss_hat_msgs::msg::RfBlockSpectrum Converter::toRfBlockSpectrum(
    const RfBlockSpectrumData& spectrum)
{
    jp_gnss_hat_msgs::msg::RfBlockSpectrum msg;

    msg.id          = spectrum.id;
    msg.data        = spectrum.data;
    msg.span        = spectrum.span;
    msg.resolution  = spectrum.resolution;
    msg.center_freq = spectrum.centerFreq;
    msg.gain        = spectrum.gain;

    return msg;
}

namespace
{

bool sameSpectrum(const std::vector<RfBlockSpectrumData>& a,
    const std::vector<RfBlockSpectrumData>& b)
{
    return std::ranges::equal(a, b,
        [](const RfBlockSpectrumData& x, const RfBlockSpectrumData& y) {
            return x.id == y.id && x.data == y.data && x.span == y.span
                && x.resolution == y.resolution
                && x.centerFreq == y.centerFreq && x.gain == y.gain;
        });
}

}  // namespace

jp_gnss_hat_msgs::msg::Navigation Converter::toNavigation(
    const Navigation& navigation) const
{
    jp_gnss_hat_msgs::msg::Navigation msg;

    msg.header = makeHeader();
    msg.hat_name = hatName_;
    msg.pvt = toPvt(navigation.pvt);
    msg.dop = toDop(navigation.dop);
    msg.geofencing = toGeofencingNav(navigation.geofencing);
    msg.rf_blocks.reserve(navigation.rfBlocks.size());
    for (const auto& rfBlock : navigation.rfBlocks)
        msg.rf_blocks.push_back(toRfBlock(rfBlock));

    return msg;
}

jp_gnss_hat_msgs::msg::Satellites Converter::toSatellites(
    const Navigation& navigation) const
{
    jp_gnss_hat_msgs::msg::Satellites msg;

    msg.header = makeHeader();
    msg.satellites.reserve(navigation.satellites.size());
    for (const auto& sat : navigation.satellites)
        msg.satellites.push_back(toSatelliteInfo(sat));

    return msg;
}

std::optional<jp_gnss_hat_msgs::msg::RfSpectrum> Converter::toRfSpectrum(
    const Navigation& navigation)
{
    if (navigation.rfBlocksSpectrumData.empty()
        || sameSpectrum(navigation.rfBlocksSpectrumData, lastSpectrum_))
        return std::nullopt;

    lastSpectrum_ = navigation.rfBlocksSpectrumData;

    jp_gnss_hat_msgs::msg::RfSpectrum msg;

    msg.header = makeHeader();
    msg.blocks.reserve(lastSpectrum_.size());
    for (const auto& spectrum : lastSpectrum_)
        msg.blocks.push_back(toRfBlockSpectrum(spectrum));

    return msg;
}

sensor_msgs::msg::NavSatFix Converter::toNavSatFix(
    const Navigation& navigation) const
{
    sensor_msgs::msg::NavSatFix fix;
    fix.header = makeHeader();
    const auto& pvt = navigation.pvt;

    // Map fix_quality to NavSatStatus
    switch (pvt.fixQuality)
    {
        case EFixQuality::Invalid:
            fix.status.status =
                sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
            break;
        case EFixQuality::GpsFix2D3D:
        case EFixQuality::PpsFix:
        case EFixQuality::DeadReckoning:
            fix.status.status =
                sensor_msgs::msg::NavSatStatus::STATUS_FIX;
            break;
        case EFixQuality::DGNSS:
            fix.status.status =
                sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX;
            break;
        case EFixQuality::FixedRTK:
        case EFixQuality::FloatRtk:
            fix.status.status =
                sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX;
            break;
        default:
            fix.status.status =
                sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;
            break;
    }

    // fix_status is gnssFixOK: when clear, the fix is outside the DOP and
    // accuracy masks (e.g. navigation_filters) and must not be used.
    if (pvt.fixStatus != EFixStatus::Active)
        fix.status.status = sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX;

    // Determine which GNSS services are in use from satellite info
    fix.status.service = 0;
    for (const auto& sat : navigation.satellites)
    {
        if (!sat.usedInFix)
            continue;
        switch (sat.gnssId)
        {
            case EGnssId::GPS:
                fix.status.service |=
                    sensor_msgs::msg::NavSatStatus::SERVICE_GPS;
                break;
            case EGnssId::Galileo:
                fix.status.service |=
                    sensor_msgs::msg::NavSatStatus::SERVICE_GALILEO;
                break;
            case EGnssId::GLONASS:
                fix.status.service |=
                    sensor_msgs::msg::NavSatStatus::SERVICE_GLONASS;
                break;
            case EGnssId::BeiDou:
                fix.status.service |=
                    sensor_msgs::msg::NavSatStatus::SERVICE_COMPASS;
                break;
            default:
                break;
        }
    }

    fix.latitude  = pvt.latitude;
    fix.longitude = pvt.longitude;
    fix.altitude  = pvt.altitude;

    // gnsshat already reports accuracies in metres
    const double hAcc_m = static_cast<double>(pvt.horizontalAccuracy);
    const double vAcc_m = static_cast<double>(pvt.verticalAccuracy);
    const double hVar = hAcc_m * hAcc_m;
    const double vVar = vAcc_m * vAcc_m;

    // position_covariance is row-major [East, North, Up]
    fix.position_covariance[0] = hVar;  // East-East
    fix.position_covariance[1] = 0.0;
    fix.position_covariance[2] = 0.0;
    fix.position_covariance[3] = 0.0;
    fix.position_covariance[4] = hVar;  // North-North
    fix.position_covariance[5] = 0.0;
    fix.position_covariance[6] = 0.0;
    fix.position_covariance[7] = 0.0;
    fix.position_covariance[8] = vVar;  // Up-Up

    fix.position_covariance_type =
        sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN;

    return fix;
}

geometry_msgs::msg::TwistWithCovarianceStamped Converter::toTwist(
    const PositionVelocityTime& pvt) const
{
    geometry_msgs::msg::TwistWithCovarianceStamped twist;
    twist.header = makeHeader();

    // ENU from the NED velocity of NAV-PVT. Unlike speed over ground and
    // heading it has a vertical part and stays valid when standing still.
    twist.twist.twist.linear.x = pvt.velocityEast;
    twist.twist.twist.linear.y = pvt.velocityNorth;
    twist.twist.twist.linear.z = -pvt.velocityDown;

    // Angular velocity not available from GNSS
    twist.twist.twist.angular.x = 0.0;
    twist.twist.twist.angular.y = 0.0;
    twist.twist.twist.angular.z = 0.0;

    // Speed accuracy → diagonal covariance
    const double sVar =
        static_cast<double>(pvt.speedAccuracy * pvt.speedAccuracy);
    // Not measured (angular velocity): a large variance, because 0 would
    // claim it is known to be exactly zero.
    constexpr double kUnknownVariance = 99.0;
    // 6×6 row-major, diagonal only
    twist.twist.covariance.fill(0.0);
    twist.twist.covariance[0]  = sVar;              // vx-vx
    twist.twist.covariance[7]  = sVar;              // vy-vy
    twist.twist.covariance[14] = sVar;              // vz-vz
    twist.twist.covariance[21] = kUnknownVariance;  // roll rate
    twist.twist.covariance[28] = kUnknownVariance;  // pitch rate
    twist.twist.covariance[35] = kUnknownVariance;  // yaw rate

    return twist;
}

std::optional<sensor_msgs::msg::TimeReference> Converter::toTimeReference(
    const PositionVelocityTime& pvt) const
{
    // A UTC time without a valid date cannot form an epoch
    if (!pvt.date.valid || !pvt.utc.valid)
        return std::nullopt;

    sensor_msgs::msg::TimeReference timeRef;
    timeRef.header = makeHeader();

    struct tm t{};
    t.tm_year = pvt.date.year - 1900;
    t.tm_mon  = pvt.date.month - 1;
    t.tm_mday = pvt.date.day;
    t.tm_hour = pvt.utc.hh;
    t.tm_min  = pvt.utc.mm;
    t.tm_sec  = pvt.utc.ss;

    // NAV-PVT gives hh:mm:ss of the nominal epoch and the exact time as a
    // signed nano from it: an epoch at the top of a second has a nano a
    // little below zero and lies in the second before ss.
    using std::chrono::nanoseconds;
    using std::chrono::seconds;
    const nanoseconds epoch = seconds(timegm(&t)) + nanoseconds(pvt.utc.nano);
    const auto epochSecond = std::chrono::floor<seconds>(epoch);
    timeRef.time_ref.sec = static_cast<int32_t>(epochSecond.count());
    timeRef.time_ref.nanosec =
        static_cast<uint32_t>((epoch - epochSecond).count());
    timeRef.source = "gnss";

    return timeRef;
}

}  // JimmyPaputto
