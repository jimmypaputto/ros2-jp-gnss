/*
 * Jimmy Paputto 2026
 */

#ifndef JP_GNSS_HAT_NODE_HPP_
#define JP_GNSS_HAT_NODE_HPP_

#include <functional>
#include <optional>

#include <jimmypaputto/GnssHat.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/twist_with_covariance_stamped.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/nav_sat_status.hpp>
#include <sensor_msgs/msg/time_reference.hpp>

#include <jp_gnss_hat_msgs/msg/navigation.hpp>
#include <jp_gnss_hat_msgs/msg/rf_spectrum.hpp>
#include <jp_gnss_hat_msgs/msg/rtk_corrections.hpp>
#include <jp_gnss_hat_msgs/msg/satellites.hpp>
#include <jp_gnss_hat_msgs/srv/get_geofencing_cfg.hpp>
#include <jp_gnss_hat_msgs/srv/get_gnss_config.hpp>
#include <jp_gnss_hat_msgs/srv/set_gnss_config.hpp>
#include <jp_gnss_hat_msgs/srv/set_node_id.hpp>

#include "Config.hpp"
#include "Converter.hpp"
#include "Rtk.hpp"
#include "Topics.hpp"


namespace JimmyPaputto
{

class GnssNode : public rclcpp_lifecycle::LifecycleNode
{
public:
    using CallbackReturn =
        rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

    GnssNode(const std::string& nodeId, const std::string& configPath);
    ~GnssNode() override;

    CallbackReturn on_configure(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_activate(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_deactivate(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_cleanup(const rclcpp_lifecycle::State& state) override;
    CallbackReturn on_shutdown(const rclcpp_lifecycle::State& state) override;

    // set_node_id calls it shortly after its response, once the new node_id is
    // saved: the owner then stops spinning and builds the node again with
    // config(), because a ROS node cannot change its name.
    void onRestart(std::function<void()> restart) { restart_ = std::move(restart); }
    bool restartRequested() const { return restartRequested_; }
    const Config& config() const { return config_; }
    // The next configure takes this instead of loading the YAML file.
    void useConfig(Config config) { pendingConfig_ = std::move(config); }

private:
    void sendNavigation(const Navigation& navigation);
    void navigationLoop(std::stop_token stopToken);
    void stopThreads();
    void releaseResources();
    void onGetGeofencingCfg(
        const jp_gnss_hat_msgs::srv::GetGeofencingCfg::Request::SharedPtr request,
        jp_gnss_hat_msgs::srv::GetGeofencingCfg::Response::SharedPtr response);
    void onGetGnssConfig(
        const jp_gnss_hat_msgs::srv::GetGnssConfig::Request::SharedPtr request,
        jp_gnss_hat_msgs::srv::GetGnssConfig::Response::SharedPtr response);
    void onSetGnssConfig(
        const jp_gnss_hat_msgs::srv::SetGnssConfig::Request::SharedPtr request,
        jp_gnss_hat_msgs::srv::SetGnssConfig::Response::SharedPtr response);
    void onSetNodeId(
        const jp_gnss_hat_msgs::srv::SetNodeId::Request::SharedPtr request,
        jp_gnss_hat_msgs::srv::SetNodeId::Response::SharedPtr response);
    void publishGraphCheck();
    std::string rollbackToActive();
    bool runTransition(std::uint8_t transitionId);

    std::unique_ptr<IGnssHat, void(*)(IGnssHat*)> hat_;
    Topics topics_;
    std::string hatName_;
    std::unique_ptr<Converter> converter_;

    rclcpp_lifecycle::LifecyclePublisher<jp_gnss_hat_msgs::msg::Navigation>::SharedPtr
        navPublisher_;
    rclcpp_lifecycle::LifecyclePublisher<jp_gnss_hat_msgs::msg::Satellites>::SharedPtr
        satellitesPub_;
    rclcpp_lifecycle::LifecyclePublisher<jp_gnss_hat_msgs::msg::RfSpectrum>::SharedPtr
        rfSpectrumPub_;
    std::jthread navigationThread_;

    rclcpp_lifecycle::LifecyclePublisher<sensor_msgs::msg::NavSatFix>::SharedPtr
        navSatFixPub_;
    rclcpp_lifecycle::LifecyclePublisher<
        geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr velPub_;
    rclcpp_lifecycle::LifecyclePublisher<
        sensor_msgs::msg::TimeReference>::SharedPtr timeRefPub_;

    std::unique_ptr<RtkBridge> rtk_;

    rclcpp::Service<jp_gnss_hat_msgs::srv::GetGeofencingCfg>::SharedPtr
        geofencingCfgService_;

    rclcpp::Service<jp_gnss_hat_msgs::srv::GetGnssConfig>::SharedPtr
        gnssConfigGetService_;
    rclcpp::Service<jp_gnss_hat_msgs::srv::SetGnssConfig>::SharedPtr
        gnssConfigSetService_;
    rclcpp::Service<jp_gnss_hat_msgs::srv::SetNodeId>::SharedPtr
        setNodeIdService_;
    std::function<void()> restart_;
    bool restartRequested_{false};
    rclcpp::TimerBase::SharedPtr restartTimer_;

    rclcpp_lifecycle::LifecyclePublisher<
        diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnosticsPub_;
    rclcpp::TimerBase::SharedPtr graphCheckTimer_;
    std::vector<std::string> graphCheckTopics_;
    std::string lastGraphCheckMessage_;
    Config config_;
    std::string configPath_;
    std::optional<Config> pendingConfig_;
};

}  // JimmyPaputto

#endif  // JP_GNSS_HAT_NODE_HPP_
