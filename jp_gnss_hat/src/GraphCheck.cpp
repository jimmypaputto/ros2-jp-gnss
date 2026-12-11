/*
 * Jimmy Paputto 2026
 */

#include "GraphCheck.hpp"

#include <utility>


namespace JimmyPaputto
{

namespace
{

std::string join(const std::vector<std::string>& items,
    const std::string& separator)
{
    std::string joined;
    for (const auto& item : items)
    {
        if (!joined.empty())
            joined += separator;
        joined += item;
    }
    return joined;
}

diagnostic_msgs::msg::KeyValue keyValue(std::string key, std::string value)
{
    diagnostic_msgs::msg::KeyValue entry;
    entry.key = std::move(key);
    entry.value = std::move(value);
    return entry;
}

}  // namespace

diagnostic_msgs::msg::DiagnosticStatus checkGraph(
    const std::string& nodeName,
    const std::string& hatName,
    const std::size_t nodesWithThisName,
    const std::vector<TopicPublishers>& topics)
{
    diagnostic_msgs::msg::DiagnosticStatus status;
    // diagnostic_updater names a status "<node name>: <task>", without the
    // leading slash of the node name.
    status.name = (nodeName.starts_with('/') ? nodeName.substr(1) : nodeName)
        + ": ROS graph";
    status.hardware_id = hatName;

    std::vector<std::string> problems;
    if (nodesWithThisName > 1)
    {
        problems.push_back(std::to_string(nodesWithThisName)
            + " nodes are named " + nodeName);
    }
    status.values.push_back(
        keyValue("nodes named " + nodeName, std::to_string(nodesWithThisName)));

    for (const auto& entry : topics)
    {
        if (entry.nodes.size() > 1)
        {
            problems.push_back(entry.topic + " has "
                + std::to_string(entry.nodes.size()) + " publishers: "
                + join(entry.nodes, ", "));
        }
        status.values.push_back(
            keyValue("publishers of " + entry.topic, join(entry.nodes, ", ")));
    }

    if (problems.empty())
    {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;
        status.message = "No other node uses the name or the topics of this node";
    }
    else
    {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = join(problems, "; ");
    }

    return status;
}

}  // JimmyPaputto
