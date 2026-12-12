/*
 * Jimmy Paputto 2026
 */

#ifndef JP_GNSS_HAT_CONFIG_HPP_
#define JP_GNSS_HAT_CONFIG_HPP_

#include <optional>
#include <string>
#include <vector>

#include <jimmypaputto/GnssHat.hpp>

#include "Ntrip.hpp"
#include "Rtk.hpp"

#include <jp_gnss_hat_msgs/msg/gnss_config.hpp>
#include <jp_gnss_hat_msgs/srv/get_geofencing_cfg.hpp>


namespace JimmyPaputto
{

class Config
{
public:
    Config() = default;

    // Returns the keys of the file that no setting reads, e.g. a misspelt one.
    std::vector<std::string> loadFromYaml(const std::string& path);
    void saveToYaml(const std::string& path) const;

    jp_gnss_hat_msgs::msg::GnssConfig toMsg() const;
    void fromMsg(const jp_gnss_hat_msgs::msg::GnssConfig& msg);

    jp_gnss_hat_msgs::srv::GetGeofencingCfg::Response toGeofencingResponse() const;

    // The name used for dynamic_model in the YAML file, e.g. "automotive".
    static const char* dynamicModelName(EDynamicModel model);
    static std::string readNodeId(const std::string& path);
    // Empty, or a letter followed by letters, digits and underscores: it ends
    // up in the node name and in the topic names.
    static bool isValidNodeId(const std::string& nodeId);
    // Replaces only node_id in the file and keeps the other keys as they are.
    static void saveNodeId(const std::string& path, const std::string& nodeId);

    GnssConfig& gnssConfig() { return gnssConfig_; }
    void gnssConfig(const GnssConfig& config) { gnssConfig_ = config; }

    bool publishStandardTopics() const { return publishStandardTopics_; }
    void publishStandardTopics(const bool value) { publishStandardTopics_ = value; }

    // From YAML only: GnssConfig has no NTRIP fields, so get_config does not
    // hand out the caster password.
    const std::optional<NtripConfig>& ntrip() const { return ntrip_; }
    void ntrip(const std::optional<NtripConfig>& value) { ntrip_ = value; }

    const std::string& nodeId() const { return nodeId_; }
    void nodeId(const std::string& value) { nodeId_ = value; }

    // From YAML only, like node_id: the TF frame of the antenna in the headers of
    // all published messages, e.g. for robot_localization's navsat_transform.
    const std::string& frameId() const { return frameId_; }
    void frameId(const std::string& value) { frameId_ = value; }

    static constexpr const char* kDefaultFrameId = "gnss_link";

private:
    GnssConfig gnssConfig_{};
    bool publishStandardTopics_{true};
    std::optional<NtripConfig> ntrip_;
    std::string nodeId_;
    std::string frameId_{kDefaultFrameId};
};

}  // JimmyPaputto

#endif  // JP_GNSS_HAT_CONFIG_HPP_
