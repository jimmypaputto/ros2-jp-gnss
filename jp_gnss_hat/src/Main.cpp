/*
 * Jimmy Paputto 2026
 */

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <lifecycle_msgs/msg/transition.hpp>
#include <rcl/arguments.h>
#include <rcl/error_handling.h>
#include <rcl_yaml_param_parser/parser.h>
#include <rclcpp/parameter_map.hpp>
#include <rclcpp/rclcpp.hpp>

#include "Config.hpp"
#include "GnssNode.hpp"


// config_file from -p, --params-file or the parameters of a launch file. Read
// from the arguments before the node exists, because node_id in that file
// gives the node its name.
static std::string resolveConfigPath()
{
    auto configPath =
        ament_index_cpp::get_package_share_directory("jp_gnss_hat")
        + "/config/gnss_config.yaml";

    const auto context =
        rclcpp::contexts::get_global_default_context()->get_rcl_context();
    rcl_params_t* overrides = nullptr;
    if (rcl_arguments_get_param_overrides(
            &context->global_arguments, &overrides) != RCL_RET_OK)
    {
        rcl_reset_error();
        return configPath;
    }
    if (!overrides)
        return configPath;

    const auto parameters =
        rclcpp::parameter_map_from(overrides, "/jp_gnss_hat");
    rcl_yaml_node_struct_fini(overrides);

    for (const auto& [nodeName, nodeParameters] : parameters)
    {
        for (const auto& parameter : nodeParameters)
        {
            if (parameter.get_name() == "config_file"
                && parameter.get_type()
                    == rclcpp::ParameterType::PARAMETER_STRING)
                configPath = parameter.as_string();
        }
    }
    return configPath;
}


namespace
{

using CallbackReturn = JimmyPaputto::GnssNode::CallbackReturn;

bool runTransition(JimmyPaputto::GnssNode& node, const std::uint8_t transition)
{
    // trigger_transition() leaves ret untouched if the transition cannot start.
    auto ret = CallbackReturn::ERROR;
    node.trigger_transition(transition, ret);
    return ret == CallbackReturn::SUCCESS;
}

}  // namespace


auto main(int argc, char** argv) -> int
{
    rclcpp::init(argc, argv);

    const auto configPath = resolveConfigPath();
    auto nodeId = JimmyPaputto::Config::readNodeId(configPath);
    // Carried over to the node built again after set_node_id renamed it.
    std::optional<JimmyPaputto::Config> config;

    while (true)
    {
        if (!JimmyPaputto::Config::isValidNodeId(nodeId))
        {
            RCLCPP_FATAL(rclcpp::get_logger("jp_gnss_hat"),
                "Invalid node_id \"%s\" in %s: use a letter followed by "
                "letters, digits and underscores",
                nodeId.c_str(), configPath.c_str());
            rclcpp::shutdown();
            return 1;
        }

        auto node =
            std::make_shared<JimmyPaputto::GnssNode>(nodeId, configPath);
        if (config)
            node->useConfig(std::move(*config));

        if (!runTransition(*node,
                lifecycle_msgs::msg::Transition::TRANSITION_CONFIGURE))
        {
            RCLCPP_FATAL(node->get_logger(),
                "Failed to configure JP GNSS HAT node");
            rclcpp::shutdown();
            return 1;
        }
        if (!runTransition(*node,
                lifecycle_msgs::msg::Transition::TRANSITION_ACTIVATE))
        {
            RCLCPP_FATAL(node->get_logger(),
                "Failed to activate JP GNSS HAT node");
            rclcpp::shutdown();
            return 1;
        }

        rclcpp::executors::MultiThreadedExecutor executor;
        node->onRestart([&executor]() { executor.cancel(); });
        executor.add_node(node->get_node_base_interface());
        executor.spin();
        executor.remove_node(node->get_node_base_interface());

        // spin() also returns once SIGINT/SIGTERM has shut the context down.
        // Lifecycle transitions cannot run from then on, so the node is not
        // deactivated: its destructor stops the navigation thread and
        // releases the HAT.
        if (!node->restartRequested() || !rclcpp::ok())
            break;

        config = node->config();
        nodeId = config->nodeId();
        runTransition(*node,
            lifecycle_msgs::msg::Transition::TRANSITION_DEACTIVATE);
        runTransition(*node, lifecycle_msgs::msg::Transition::TRANSITION_CLEANUP);
    }

    rclcpp::shutdown();
    return 0;
}
