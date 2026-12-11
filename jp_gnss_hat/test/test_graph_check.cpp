/*
 * Jimmy Paputto 2026
 */

#include <gtest/gtest.h>

#include "../src/GraphCheck.hpp"


namespace JimmyPaputto::test
{

using diagnostic_msgs::msg::DiagnosticStatus;

TEST(GraphCheck, AloneIsOk)
{
    const auto status = checkGraph("/jp_gnss_hat_rover", "L1/L5 GNSS RTK HAT", 1, {
        {.topic = "/gnss/rover/navigation", .nodes = {"/jp_gnss_hat_rover"}},
        {.topic = "/gps/fix", .nodes = {"/jp_gnss_hat_rover"}},
    });

    EXPECT_EQ(status.level, DiagnosticStatus::OK);
    EXPECT_EQ(status.name, "jp_gnss_hat_rover: ROS graph");
    EXPECT_EQ(status.hardware_id, "L1/L5 GNSS RTK HAT");
}

TEST(GraphCheck, SecondPublisherWarnsWithItsName)
{
    const auto status = checkGraph("/jp_gnss_hat_rover", "L1/L5 GNSS RTK HAT", 1, {
        {.topic = "/gnss/rover/navigation", .nodes = {"/jp_gnss_hat_rover"}},
        {.topic = "/gps/fix", .nodes = {"/jp_gnss_hat_rover", "/jp_gnss_hat"}},
    });

    EXPECT_EQ(status.level, DiagnosticStatus::WARN);
    EXPECT_EQ(status.message,
        "/gps/fix has 2 publishers: /jp_gnss_hat_rover, /jp_gnss_hat");
}

TEST(GraphCheck, SameNodeNameWarns)
{
    const auto status = checkGraph("/jp_gnss_hat", "L1 GNSS HAT", 2, {
        {.topic = "/gnss/navigation", .nodes = {"/jp_gnss_hat", "/jp_gnss_hat"}},
    });

    EXPECT_EQ(status.level, DiagnosticStatus::WARN);
    EXPECT_EQ(status.message,
        "2 nodes are named /jp_gnss_hat; "
        "/gnss/navigation has 2 publishers: /jp_gnss_hat, /jp_gnss_hat");
}

TEST(GraphCheck, RoverWithOneBaseIsOk)
{
    const auto status = checkGraph("/jp_gnss_hat_rover", "L1/L5 GNSS RTK HAT", 1, {
        {.topic = "/gnss/rtk/corrections", .nodes = {"/jp_gnss_hat_base"}},
    });

    EXPECT_EQ(status.level, DiagnosticStatus::OK);
}

TEST(GraphCheck, ValuesListThePublishers)
{
    const auto status = checkGraph("/jp_gnss_hat", "L1 GNSS HAT", 1, {
        {.topic = "/gps/fix", .nodes = {"/jp_gnss_hat"}},
    });

    ASSERT_EQ(status.values.size(), 2u);
    EXPECT_EQ(status.values[0].key, "nodes named /jp_gnss_hat");
    EXPECT_EQ(status.values[0].value, "1");
    EXPECT_EQ(status.values[1].key, "publishers of /gps/fix");
    EXPECT_EQ(status.values[1].value, "/jp_gnss_hat");
}

}  // JimmyPaputto::test
