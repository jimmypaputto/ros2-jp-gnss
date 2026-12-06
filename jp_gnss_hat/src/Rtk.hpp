/*
 * Jimmy Paputto 2026
 */

#ifndef JP_GNSS_HAT_RTK_HPP_
#define JP_GNSS_HAT_RTK_HPP_

#include <memory>
#include <optional>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include <jimmypaputto/GnssHat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <yaml-cpp/yaml.h>

#include <jp_gnss_hat_msgs/msg/gnss_config.hpp>
#include <jp_gnss_hat_msgs/msg/rtk_corrections.hpp>

#include "Ntrip.hpp"


namespace JimmyPaputto
{

class RtkBridge
{
public:
    RtkBridge(rclcpp_lifecycle::LifecycleNode& node, const std::string& frameId);
    ~RtkBridge();

    bool initialize(const GnssConfig& config, IRtk* rtk,
        const std::string& correctionsTopic,
        const std::optional<NtripConfig>& ntrip);
    void updatePosition(const PositionVelocityTime& pvt);
    // A base publishes every epoch of its corrections from its own thread
    // while the node is active; on a rover these do nothing.
    void startCorrectionsThread();
    void stopCorrectionsThread();
    void onCorrections(const jp_gnss_hat_msgs::msg::RtkCorrections::SharedPtr msg);

    static RtkConfig fromYaml(const YAML::Node& rtkNode);
    static void toYaml(YAML::Emitter& out, const RtkConfig& cfg,
        const std::optional<NtripConfig>& ntrip = std::nullopt);

    static void toMsg(const RtkConfig& cfg, jp_gnss_hat_msgs::msg::GnssConfig& msg);
    static RtkConfig fromMsg(const jp_gnss_hat_msgs::msg::GnssConfig& msg);
    static const char* correctionsName(ERtkCorrections corrections);

private:
    void publishCorrections(std::stop_token stopToken);

    rclcpp_lifecycle::LifecycleNode& node_;
    std::string frameId_;
    const IBase* rtkBase_{nullptr};
    IRover* rover_{nullptr};
    // Only a base has a publisher.
    rclcpp_lifecycle::LifecyclePublisher<
        jp_gnss_hat_msgs::msg::RtkCorrections>::SharedPtr pub_;
    rclcpp::Subscription<jp_gnss_hat_msgs::msg::RtkCorrections>::SharedPtr sub_;
    std::vector<std::vector<uint8_t>> bufor_;
    std::unique_ptr<NtripRoverLink> ntripRover_;
    std::unique_ptr<NtripBaseLink> ntripBase_;
    std::jthread correctionsThread_;
};

}  // JimmyPaputto

#endif  // JP_GNSS_HAT_RTK_HPP_
