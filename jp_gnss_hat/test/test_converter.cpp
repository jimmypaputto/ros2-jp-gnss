/*
 * Jimmy Paputto 2026
 */

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>

#include "../src/Converter.hpp"


namespace JimmyPaputto::test
{

class ConverterTest : public ::testing::Test
{
protected:
    void SetUp() override
    {
        converter_ = std::make_unique<Converter>(
            "L1/L5 GNSS RTK HAT", "gnss_frame");
    }

    Navigation makeNavigation() const
    {
        Navigation nav;

        nav.pvt.iTOW = 52245400;
        nav.pvt.fixQuality = EFixQuality::GpsFix2D3D;
        nav.pvt.fixStatus = EFixStatus::Active;
        nav.pvt.fixType = EFixType::Fix3D;
        nav.pvt.latitude = 52.2297;
        nav.pvt.longitude = 21.0122;
        nav.pvt.altitude = 130.0;
        nav.pvt.altitudeMSL = 125.0;
        nav.pvt.velocityNorth = 0.0f;
        nav.pvt.velocityEast = 1.5f;
        nav.pvt.velocityDown = 0.0f;
        nav.pvt.speedOverGround = 1.5f;
        nav.pvt.speedAccuracy = 0.1f;
        nav.pvt.heading = 90.0f;
        nav.pvt.headingAccuracy = 1.0f;
        nav.pvt.horizontalAccuracy = 1.5f;  // m
        nav.pvt.verticalAccuracy = 2.0f;    // m
        nav.pvt.satellitesUsedInFix = 12;
        nav.pvt.utc = {.hh = 14, .mm = 30, .ss = 45, .nano = 400'000'123,
                       .valid = true, .fullyResolved = true, .confirmed = true,
                       .accuracy = 20};
        nav.pvt.date = {.day = 15, .month = 3, .year = 2026, .valid = true,
                        .confirmed = true};

        nav.dop.iTOW = 52245400;
        nav.dop.geometric = 1.2f;
        nav.dop.position = 1.1f;
        nav.dop.time = 0.9f;
        nav.dop.vertical = 0.8f;
        nav.dop.horizontal = 0.7f;
        nav.dop.northing = 0.6f;
        nav.dop.easting = 0.5f;

        nav.geofencing.nav.iTOW = 12345;
        nav.geofencing.nav.geofencingStatus =
            EGeofencingStatus::Active;
        nav.geofencing.nav.numberOfGeofences = 1;
        nav.geofencing.nav.combinedState = EGeofenceStatus::Inside;
        nav.geofencing.nav.geofencesStatus.fill(EGeofenceStatus::Unknown);
        nav.geofencing.nav.geofencesStatus[0] = EGeofenceStatus::Inside;

        RfBlock rf{};
        rf.id = 1;
        rf.gnssBand = EGnssBand::L2orL5;
        rf.jammingState = EJammingState::Ok_NoSignificantJamming;
        rf.antennaStatus = EAntennaStatus::Ok;
        rf.antennaPower = EAntennaPower::On;
        rf.postStatus = 0;
        rf.noisePerMS = 100;
        rf.agcMonitor = 50.0f;
        rf.cwInterferenceSuppressionLevel = 0.0f;
        rf.ofsI = 1; rf.magI = 2; rf.ofsQ = 3; rf.magQ = 4;
        nav.rfBlocks.push_back(rf);

        SatelliteInfo sat{};
        sat.gnssId = EGnssId::GPS;
        sat.svId = 5;
        sat.cno = 40;
        sat.elevation = 45;
        sat.azimuth = 180;
        sat.quality = ESvQuality::CodeAndCarrierLocked3;
        sat.usedInFix = true;
        sat.healthy = true;
        sat.diffCorr = false;
        sat.ephAvail = true;
        sat.almAvail = true;
        nav.satellites.push_back(sat);

        SatelliteInfo satGal{};
        satGal.gnssId = EGnssId::Galileo;
        satGal.svId = 12;
        satGal.cno = 38;
        satGal.elevation = 60;
        satGal.azimuth = 90;
        satGal.quality = ESvQuality::CodeAndCarrierLocked2;
        satGal.usedInFix = true;
        satGal.healthy = true;
        nav.satellites.push_back(satGal);

        return nav;
    }

    const rclcpp::Time stamp_{1234, 5678, RCL_ROS_TIME};
    std::unique_ptr<Converter> converter_;
};


// --- toNavigation ---

TEST_F(ConverterTest, NavigationPvtFields)
{
    const auto nav = makeNavigation();
    const auto msg = converter_->toNavigation(nav, stamp_);

    EXPECT_EQ(msg.header.frame_id, "gnss_frame");
    EXPECT_EQ(msg.hat_name, "L1/L5 GNSS RTK HAT");

    EXPECT_EQ(msg.pvt.itow, 52245400u);
    EXPECT_EQ(msg.pvt.fix_quality,
              static_cast<uint8_t>(EFixQuality::GpsFix2D3D));
    EXPECT_EQ(msg.pvt.fix_status,
              static_cast<uint8_t>(EFixStatus::Active));
    EXPECT_EQ(msg.pvt.fix_type,
              static_cast<uint8_t>(EFixType::Fix3D));
    EXPECT_DOUBLE_EQ(msg.pvt.latitude, 52.2297);
    EXPECT_DOUBLE_EQ(msg.pvt.longitude, 21.0122);
    EXPECT_DOUBLE_EQ(msg.pvt.altitude, 130.0);
    EXPECT_DOUBLE_EQ(msg.pvt.altitude_msl, 125.0);
    EXPECT_FLOAT_EQ(msg.pvt.velocity_north, 0.0f);
    EXPECT_FLOAT_EQ(msg.pvt.velocity_east, 1.5f);
    EXPECT_FLOAT_EQ(msg.pvt.velocity_down, 0.0f);
    EXPECT_FLOAT_EQ(msg.pvt.speed_over_ground, 1.5f);
    EXPECT_FLOAT_EQ(msg.pvt.heading, 90.0f);
    EXPECT_EQ(msg.pvt.satellites_used_in_fix, 12);
    EXPECT_EQ(msg.pvt.utc_hours, 14);
    EXPECT_EQ(msg.pvt.utc_minutes, 30);
    EXPECT_EQ(msg.pvt.utc_seconds, 45);
    EXPECT_EQ(msg.pvt.utc_nano, 400'000'123);
    EXPECT_TRUE(msg.pvt.utc_valid);
}

// The RTK HAT reports heights to 0.1 mm, which float32 does not hold.
TEST_F(ConverterTest, NavigationAltitudeKeepsSubMillimetre)
{
    auto nav = makeNavigation();
    nav.pvt.altitude = 130.1234;
    nav.pvt.altitudeMSL = 2096.5432;

    const auto msg = converter_->toNavigation(nav, stamp_);
    EXPECT_DOUBLE_EQ(msg.pvt.altitude, 130.1234);
    EXPECT_DOUBLE_EQ(msg.pvt.altitude_msl, 2096.5432);
    EXPECT_DOUBLE_EQ(converter_->toNavSatFix(nav, stamp_).altitude, 130.1234);
}

TEST_F(ConverterTest, NavigationLastCorrectionAge)
{
    auto nav = makeNavigation();

    nav.pvt.lastCorrectionAge = ECorrectionAge::Under1s;
    EXPECT_EQ(converter_->toNavigation(nav, stamp_).pvt.last_correction_age, 1);
    nav.pvt.lastCorrectionAge = ECorrectionAge::From30To45s;
    EXPECT_EQ(converter_->toNavigation(nav, stamp_).pvt.last_correction_age, 8);
    nav.pvt.lastCorrectionAge = ECorrectionAge::AtLeast120s;
    EXPECT_EQ(
        converter_->toNavigation(nav, stamp_).pvt.last_correction_age, 12);
    nav.pvt.lastCorrectionAge = ECorrectionAge::NotAvailable;
    EXPECT_EQ(converter_->toNavigation(nav, stamp_).pvt.last_correction_age, 0);

    // Without corrections the age is NotAvailable, the zero of the enum.
    nav.pvt = PositionVelocityTime{};
    EXPECT_EQ(converter_->toNavigation(nav, stamp_).pvt.last_correction_age, 0);
}

TEST_F(ConverterTest, NavigationDopFields)
{
    const auto nav = makeNavigation();
    const auto msg = converter_->toNavigation(nav, stamp_);

    EXPECT_EQ(msg.dop.itow, 52245400u);
    EXPECT_FLOAT_EQ(msg.dop.geometric, 1.2f);
    EXPECT_FLOAT_EQ(msg.dop.position, 1.1f);
    EXPECT_FLOAT_EQ(msg.dop.time, 0.9f);
    EXPECT_FLOAT_EQ(msg.dop.vertical, 0.8f);
    EXPECT_FLOAT_EQ(msg.dop.horizontal, 0.7f);
    EXPECT_FLOAT_EQ(msg.dop.northing, 0.6f);
    EXPECT_FLOAT_EQ(msg.dop.easting, 0.5f);
}

TEST_F(ConverterTest, NavigationGeofencingFields)
{
    const auto nav = makeNavigation();
    const auto msg = converter_->toNavigation(nav, stamp_);

    EXPECT_EQ(msg.geofencing.itow, 12345u);
    EXPECT_EQ(msg.geofencing.geofencing_status,
              static_cast<uint8_t>(EGeofencingStatus::Active));
    EXPECT_EQ(msg.geofencing.number_of_geofences, 1);
    EXPECT_EQ(msg.geofencing.combined_state,
              static_cast<uint8_t>(EGeofenceStatus::Inside));
}

TEST_F(ConverterTest, NavigationRfBlockFields)
{
    const auto nav = makeNavigation();
    const auto msg = converter_->toNavigation(nav, stamp_);

    ASSERT_EQ(msg.rf_blocks.size(), 1u);
    EXPECT_EQ(msg.rf_blocks[0].band, 1);
    EXPECT_EQ(msg.rf_blocks[0].gnss_band,
              static_cast<uint8_t>(EGnssBand::L2orL5));
    EXPECT_EQ(msg.rf_blocks[0].jamming_state,
              static_cast<uint8_t>(EJammingState::Ok_NoSignificantJamming));
    EXPECT_EQ(msg.rf_blocks[0].noise_per_ms, 100);
    EXPECT_FLOAT_EQ(msg.rf_blocks[0].agc_monitor, 50.0f);
}

TEST_F(ConverterTest, SatelliteFields)
{
    const auto nav = makeNavigation();
    const auto msg = converter_->toSatellites(nav, stamp_);

    EXPECT_EQ(msg.header.frame_id, "gnss_frame");
    ASSERT_EQ(msg.satellites.size(), 2u);
    EXPECT_EQ(msg.satellites[0].gnss_id,
              static_cast<uint8_t>(EGnssId::GPS));
    EXPECT_EQ(msg.satellites[0].sv_id, 5);
    EXPECT_EQ(msg.satellites[0].cno, 40);
    EXPECT_TRUE(msg.satellites[0].used_in_fix);
    EXPECT_EQ(msg.satellites[1].gnss_id,
              static_cast<uint8_t>(EGnssId::Galileo));
}

static RfBlockSpectrumData makeSpectrum(const uint8_t level)
{
    RfBlockSpectrumData spectrum{};
    spectrum.id = 0;
    spectrum.data.assign(256, level);
    spectrum.span = 128000000;
    spectrum.resolution = 500000;
    spectrum.centerFreq = 1583400000;
    spectrum.gain = 54;
    return spectrum;
}

TEST_F(ConverterTest, SpectrumFields)
{
    auto nav = makeNavigation();
    nav.rfBlocksSpectrumData.push_back(makeSpectrum(80));
    const auto msg = converter_->toRfSpectrum(nav, stamp_);

    ASSERT_TRUE(msg.has_value());
    EXPECT_EQ(msg->header.frame_id, "gnss_frame");
    ASSERT_EQ(msg->blocks.size(), 1u);
    EXPECT_EQ(msg->blocks[0].id, 0);
    ASSERT_EQ(msg->blocks[0].data.size(), 256u);
    EXPECT_EQ(msg->blocks[0].data[0], 80);
    EXPECT_EQ(msg->blocks[0].span, 128000000u);
    EXPECT_EQ(msg->blocks[0].resolution, 500000u);
    EXPECT_EQ(msg->blocks[0].center_freq, 1583400000u);
    EXPECT_EQ(msg->blocks[0].gain, 54);
}

TEST_F(ConverterTest, SpectrumOnlyOncePerSpectrum)
{
    auto nav = makeNavigation();
    nav.rfBlocksSpectrumData.push_back(makeSpectrum(80));

    EXPECT_TRUE(converter_->toRfSpectrum(nav, stamp_).has_value());
    EXPECT_FALSE(converter_->toRfSpectrum(nav, stamp_).has_value());
    EXPECT_FALSE(converter_->toRfSpectrum(nav, stamp_).has_value());

    nav.rfBlocksSpectrumData[0].data[100] = 81;
    EXPECT_TRUE(converter_->toRfSpectrum(nav, stamp_).has_value());
    EXPECT_FALSE(converter_->toRfSpectrum(nav, stamp_).has_value());
}

TEST_F(ConverterTest, WithoutSpectrumNothingToPublish)
{
    const auto nav = makeNavigation();
    EXPECT_FALSE(converter_->toRfSpectrum(nav, stamp_).has_value());
}


// --- toNavSatFix ---

TEST_F(ConverterTest, NavSatFixPosition)
{
    const auto nav = makeNavigation();
    const auto fix = converter_->toNavSatFix(nav, stamp_);

    EXPECT_DOUBLE_EQ(fix.latitude, 52.2297);
    EXPECT_DOUBLE_EQ(fix.longitude, 21.0122);
    EXPECT_DOUBLE_EQ(fix.altitude, 130.0);
}

TEST_F(ConverterTest, StandardMessagesUseFrameId)
{
    const auto nav = makeNavigation();
    EXPECT_EQ(converter_->toNavSatFix(nav, stamp_).header.frame_id,
        "gnss_frame");
    EXPECT_EQ(converter_->toTwist(nav.pvt, stamp_).header.frame_id,
        "gnss_frame");
}

static void expectStamp(const builtin_interfaces::msg::Time& stamp)
{
    EXPECT_EQ(stamp.sec, 1234);
    EXPECT_EQ(stamp.nanosec, 5678u);
}

TEST_F(ConverterTest, EveryMessageOfAnEpochHasItsStamp)
{
    auto nav = makeNavigation();
    nav.rfBlocksSpectrumData.push_back(makeSpectrum(80));

    expectStamp(converter_->toNavigation(nav, stamp_).header.stamp);
    expectStamp(converter_->toSatellites(nav, stamp_).header.stamp);
    expectStamp(converter_->toRfSpectrum(nav, stamp_).value().header.stamp);
    expectStamp(converter_->toNavSatFix(nav, stamp_).header.stamp);
    expectStamp(converter_->toTwist(nav.pvt, stamp_).header.stamp);
    expectStamp(
        converter_->toTimeReference(nav.pvt, stamp_).value().header.stamp);
}

TEST_F(ConverterTest, NavSatFixCovariance)
{
    const auto nav = makeNavigation();
    const auto fix = converter_->toNavSatFix(nav, stamp_);

    // gnsshat reports accuracy in metres: variance = accuracy²
    const double hVar = 1.5 * 1.5;
    const double vVar = 2.0 * 2.0;

    EXPECT_DOUBLE_EQ(fix.position_covariance[0], hVar);
    EXPECT_DOUBLE_EQ(fix.position_covariance[4], hVar);
    EXPECT_DOUBLE_EQ(fix.position_covariance[8], vVar);
    EXPECT_EQ(fix.position_covariance_type,
              sensor_msgs::msg::NavSatFix::COVARIANCE_TYPE_DIAGONAL_KNOWN);
}

TEST_F(ConverterTest, NavSatFixCovarianceIsSquareOfMetres)
{
    auto nav = makeNavigation();
    nav.pvt.horizontalAccuracy = 0.014f;
    nav.pvt.verticalAccuracy = 25.0f;
    const auto fix = converter_->toNavSatFix(nav, stamp_);

    const double h = static_cast<double>(0.014f);
    EXPECT_DOUBLE_EQ(fix.position_covariance[0], h * h);
    EXPECT_DOUBLE_EQ(fix.position_covariance[4], h * h);
    EXPECT_DOUBLE_EQ(fix.position_covariance[8], 625.0);
    for (const auto i : {1, 2, 3, 5, 6, 7})
        EXPECT_DOUBLE_EQ(fix.position_covariance[i], 0.0);
}

TEST_F(ConverterTest, NavSatFixStatusMapping)
{
    auto nav = makeNavigation();

    // GpsFix2D3D → STATUS_FIX
    nav.pvt.fixQuality = EFixQuality::GpsFix2D3D;
    EXPECT_EQ(converter_->toNavSatFix(nav, stamp_).status.status,
              sensor_msgs::msg::NavSatStatus::STATUS_FIX);

    // DGNSS → STATUS_SBAS_FIX
    nav.pvt.fixQuality = EFixQuality::DGNSS;
    EXPECT_EQ(converter_->toNavSatFix(nav, stamp_).status.status,
              sensor_msgs::msg::NavSatStatus::STATUS_SBAS_FIX);

    // FixedRTK → STATUS_GBAS_FIX
    nav.pvt.fixQuality = EFixQuality::FixedRTK;
    EXPECT_EQ(converter_->toNavSatFix(nav, stamp_).status.status,
              sensor_msgs::msg::NavSatStatus::STATUS_GBAS_FIX);

    // Invalid → STATUS_NO_FIX
    nav.pvt.fixQuality = EFixQuality::Invalid;
    EXPECT_EQ(converter_->toNavSatFix(nav, stamp_).status.status,
              sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX);
}

TEST_F(ConverterTest, NavSatFixNoFixWithoutGnssFixOk)
{
    auto nav = makeNavigation();
    nav.pvt.fixStatus = EFixStatus::Void;

    for (const auto quality : {EFixQuality::GpsFix2D3D, EFixQuality::DGNSS,
            EFixQuality::FloatRtk, EFixQuality::FixedRTK})
    {
        nav.pvt.fixQuality = quality;
        EXPECT_EQ(converter_->toNavSatFix(nav, stamp_).status.status,
                  sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX)
            << static_cast<int>(quality);
    }
}

TEST_F(ConverterTest, NavSatFixServiceDetection)
{
    const auto nav = makeNavigation();
    const auto fix = converter_->toNavSatFix(nav, stamp_);

    EXPECT_TRUE(fix.status.service &
                sensor_msgs::msg::NavSatStatus::SERVICE_GPS);
    EXPECT_TRUE(fix.status.service &
                sensor_msgs::msg::NavSatStatus::SERVICE_GALILEO);
}


// --- toTwist ---

TEST_F(ConverterTest, TwistIsEnuFromNed)
{
    auto nav = makeNavigation();
    nav.pvt.velocityNorth = 1.5f;
    nav.pvt.velocityEast = -0.5f;
    nav.pvt.velocityDown = 0.2f;
    const auto twist = converter_->toTwist(nav.pvt, stamp_);

    EXPECT_NEAR(twist.twist.twist.linear.x, -0.5, 1e-6);  // East
    EXPECT_NEAR(twist.twist.twist.linear.y, 1.5, 1e-6);   // North
    EXPECT_NEAR(twist.twist.twist.linear.z, -0.2, 1e-6);  // Up
}

TEST_F(ConverterTest, TwistCovariance)
{
    const auto nav = makeNavigation();
    const auto twist = converter_->toTwist(nav.pvt, stamp_);

    const double sVar = 0.1 * 0.1;  // speedAccuracy = 0.1
    EXPECT_NEAR(twist.twist.covariance[0], sVar, 1e-6);   // vx-vx
    EXPECT_NEAR(twist.twist.covariance[7], sVar, 1e-6);   // vy-vy
    EXPECT_NEAR(twist.twist.covariance[14], sVar, 1e-6);  // vz-vz
    // Angular velocity is not measured: unknown, not "exactly zero"
    EXPECT_DOUBLE_EQ(twist.twist.covariance[21], 99.0);
    EXPECT_DOUBLE_EQ(twist.twist.covariance[28], 99.0);
    EXPECT_DOUBLE_EQ(twist.twist.covariance[35], 99.0);
}


// --- toTimeReference ---

TEST_F(ConverterTest, TimeReferenceValid)
{
    const auto nav = makeNavigation();
    const auto timeRef = converter_->toTimeReference(nav.pvt, stamp_);

    ASSERT_TRUE(timeRef.has_value());
    EXPECT_EQ(timeRef->header.frame_id, "gnss_frame");
    // 2026-03-15 14:30:45.400000123 UTC
    EXPECT_EQ(timeRef->time_ref.sec, 1773585045);
    EXPECT_EQ(timeRef->time_ref.nanosec, 400'000'123u);
    EXPECT_EQ(timeRef->source, "gnss");
}

// The receiver reports the epoch at the top of a second as that second with
// a nano slightly below zero.
TEST_F(ConverterTest, TimeReferenceNegativeNanoIsBeforeTheSecond)
{
    auto nav = makeNavigation();
    nav.pvt.utc.nano = -464'245;

    const auto timeRef = converter_->toTimeReference(nav.pvt, stamp_);

    ASSERT_TRUE(timeRef.has_value());
    EXPECT_EQ(timeRef->time_ref.sec, 1773585044);
    EXPECT_EQ(timeRef->time_ref.nanosec, 999'535'755u);
}

TEST_F(ConverterTest, TimeReferenceSkippedWithoutValidDate)
{
    auto nav = makeNavigation();
    nav.pvt.date.valid = false;

    EXPECT_FALSE(converter_->toTimeReference(nav.pvt, stamp_).has_value());
}

TEST_F(ConverterTest, TimeReferenceSkippedWithoutValidUtc)
{
    auto nav = makeNavigation();
    nav.pvt.utc.valid = false;

    EXPECT_FALSE(converter_->toTimeReference(nav.pvt, stamp_).has_value());
}


}  // JimmyPaputto::test
