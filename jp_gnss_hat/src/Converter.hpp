/*
 * Jimmy Paputto 2026
 */

#ifndef JIMMY_PAPUTTO_CONVERTERS_HPP_
#define JIMMY_PAPUTTO_CONVERTERS_HPP_

#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <jimmypaputto/GnssHat.hpp>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <sensor_msgs/msg/time_reference.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>

#include <jp_gnss_hat_msgs/msg/navigation.hpp>
#include <jp_gnss_hat_msgs/msg/rf_spectrum.hpp>
#include <jp_gnss_hat_msgs/msg/rtk_corrections.hpp>
#include <jp_gnss_hat_msgs/msg/satellites.hpp>


namespace JimmyPaputto
{

class Converter
{
public:
    // frameId is the antenna TF frame in every header; hatName fills
    // Navigation.hat_name. Every header takes the given stamp, one per epoch,
    // so all the messages of an epoch carry the same time.
    Converter(std::string hatName, std::string frameId);

    jp_gnss_hat_msgs::msg::Navigation toNavigation(
        const Navigation& navigation, const rclcpp::Time& stamp) const;
    jp_gnss_hat_msgs::msg::Satellites toSatellites(
        const Navigation& navigation, const rclcpp::Time& stamp) const;
    // Empty while the spectrum is the one returned before: gnsshat hands out
    // the last UBX-MON-SPAN with every epoch, and it comes once per second.
    std::optional<jp_gnss_hat_msgs::msg::RfSpectrum> toRfSpectrum(
        const Navigation& navigation, const rclcpp::Time& stamp);
    sensor_msgs::msg::NavSatFix toNavSatFix(
        const Navigation& navigation, const rclcpp::Time& stamp) const;
    geometry_msgs::msg::TwistWithCovarianceStamped toTwist(
        const PositionVelocityTime& pvt, const rclcpp::Time& stamp) const;
    std::optional<sensor_msgs::msg::TimeReference> toTimeReference(
        const PositionVelocityTime& pvt, const rclcpp::Time& stamp) const;

private:
    std_msgs::msg::Header makeHeader(const rclcpp::Time& stamp) const;

    static jp_gnss_hat_msgs::msg::PositionVelocityTime toPvt(
        const PositionVelocityTime& pvt);
    static jp_gnss_hat_msgs::msg::DilutionOverPrecision toDop(
        const DilutionOverPrecision& dop);
    static jp_gnss_hat_msgs::msg::GeofencingNav toGeofencingNav(
        const Geofencing& geofencing);
    static jp_gnss_hat_msgs::msg::RfBlock toRfBlock(
        const RfBlock& rfBlock);
    static jp_gnss_hat_msgs::msg::SatelliteInfo toSatelliteInfo(
        const SatelliteInfo& sat);
    static jp_gnss_hat_msgs::msg::RfBlockSpectrum toRfBlockSpectrum(
        const RfBlockSpectrumData& spectrum);

    std::string hatName_;
    std::string frameId_;
    std::vector<RfBlockSpectrumData> lastSpectrum_;
};

}  // JimmyPaputto

#endif  // JIMMY_PAPUTTO_CONVERTERS_HPP_
