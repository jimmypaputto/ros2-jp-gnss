/*
 * Jimmy Paputto 2026
 */

#ifndef JP_GNSS_HAT_GRAPH_CHECK_HPP_
#define JP_GNSS_HAT_GRAPH_CHECK_HPP_

#include <cstddef>
#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_status.hpp>


namespace JimmyPaputto
{

struct TopicPublishers
{
    std::string topic;
    std::vector<std::string> nodes;
};

// Warns when another node in the ROS graph has the same name as this one or
// publishes on one of its topics: the subscribers would then mix the data of
// two receivers. nodeName is fully qualified, e.g. "/jp_gnss_hat_rover".
diagnostic_msgs::msg::DiagnosticStatus checkGraph(
    const std::string& nodeName,
    const std::string& hatName,
    std::size_t nodesWithThisName,
    const std::vector<TopicPublishers>& topics);

}  // JimmyPaputto

#endif  // JP_GNSS_HAT_GRAPH_CHECK_HPP_
