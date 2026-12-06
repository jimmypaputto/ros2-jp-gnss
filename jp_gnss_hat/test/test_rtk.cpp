/*
 * Jimmy Paputto 2026
 */

#include <chrono>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <variant>

#include <gtest/gtest.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <yaml-cpp/yaml.h>

#include "../src/Rtk.hpp"


namespace JimmyPaputto::test
{

// --- fromMsg / toMsg round-trip ---

TEST(RtkMsgRoundTrip, RoverMode)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.rtk_mode = static_cast<uint8_t>(ERtkMode::Rover);

    const auto cfg = RtkBridge::fromMsg(msg);
    EXPECT_EQ(cfg.mode, ERtkMode::Rover);
    EXPECT_FALSE(cfg.base.has_value());

    jp_gnss_hat_msgs::msg::GnssConfig out{};
    RtkBridge::toMsg(cfg, out);
    EXPECT_EQ(out.rtk_mode, msg.rtk_mode);
}

TEST(RtkMsgRoundTrip, BaseSurveyIn)
{
    jp_gnss_hat_msgs::msg::GnssConfig original{};
    original.rtk_mode = static_cast<uint8_t>(ERtkMode::Base);
    original.rtk_base_type = 0;
    original.rtk_min_observation_time_s = 120;
    original.rtk_required_accuracy_m = 1.5;

    const auto cfg = RtkBridge::fromMsg(original);
    ASSERT_EQ(cfg.mode, ERtkMode::Base);
    ASSERT_TRUE(cfg.base.has_value());
    ASSERT_TRUE(std::holds_alternative<BaseConfig::SurveyIn>(
        cfg.base->mode));

    const auto& si = std::get<BaseConfig::SurveyIn>(cfg.base->mode);
    EXPECT_EQ(si.minimumObservationTime_s, 120u);
    EXPECT_DOUBLE_EQ(si.requiredPositionAccuracy_m, 1.5);

    jp_gnss_hat_msgs::msg::GnssConfig restored{};
    RtkBridge::toMsg(cfg, restored);
    EXPECT_EQ(restored.rtk_mode, original.rtk_mode);
    EXPECT_EQ(restored.rtk_base_type, original.rtk_base_type);
    EXPECT_EQ(restored.rtk_min_observation_time_s,
              original.rtk_min_observation_time_s);
    EXPECT_DOUBLE_EQ(restored.rtk_required_accuracy_m,
                     original.rtk_required_accuracy_m);
}

TEST(RtkMsgRoundTrip, BaseFixedEcef)
{
    jp_gnss_hat_msgs::msg::GnssConfig original{};
    original.rtk_mode = static_cast<uint8_t>(ERtkMode::Base);
    original.rtk_base_type = 1;
    original.rtk_ecef_x_m = 3856242.0;
    original.rtk_ecef_y_m = 1456789.0;
    original.rtk_ecef_z_m = 5021456.0;
    original.rtk_position_accuracy_m = 0.01;

    const auto cfg = RtkBridge::fromMsg(original);
    ASSERT_EQ(cfg.mode, ERtkMode::Base);
    ASSERT_TRUE(cfg.base.has_value());
    ASSERT_TRUE(std::holds_alternative<BaseConfig::FixedPosition>(
        cfg.base->mode));

    const auto& fp =
        std::get<BaseConfig::FixedPosition>(cfg.base->mode);
    ASSERT_TRUE(std::holds_alternative<BaseConfig::FixedPosition::Ecef>(
        fp.position));

    const auto& ecef =
        std::get<BaseConfig::FixedPosition::Ecef>(fp.position);
    EXPECT_DOUBLE_EQ(ecef.x_m, 3856242.0);
    EXPECT_DOUBLE_EQ(ecef.y_m, 1456789.0);
    EXPECT_DOUBLE_EQ(ecef.z_m, 5021456.0);
    EXPECT_DOUBLE_EQ(fp.positionAccuracy_m, 0.01);

    jp_gnss_hat_msgs::msg::GnssConfig restored{};
    RtkBridge::toMsg(cfg, restored);
    EXPECT_EQ(restored.rtk_base_type, 1);
    EXPECT_DOUBLE_EQ(restored.rtk_ecef_x_m, original.rtk_ecef_x_m);
    EXPECT_DOUBLE_EQ(restored.rtk_ecef_y_m, original.rtk_ecef_y_m);
    EXPECT_DOUBLE_EQ(restored.rtk_ecef_z_m, original.rtk_ecef_z_m);
    EXPECT_DOUBLE_EQ(restored.rtk_position_accuracy_m,
                     original.rtk_position_accuracy_m);
}

TEST(RtkMsgRoundTrip, BaseFixedLla)
{
    jp_gnss_hat_msgs::msg::GnssConfig original{};
    original.rtk_mode = static_cast<uint8_t>(ERtkMode::Base);
    original.rtk_base_type = 2;
    original.rtk_lla_latitude_deg = 52.2297;
    original.rtk_lla_longitude_deg = 21.0122;
    original.rtk_lla_height_m = 120.0;
    original.rtk_position_accuracy_m = 0.01;

    const auto cfg = RtkBridge::fromMsg(original);
    ASSERT_EQ(cfg.mode, ERtkMode::Base);
    ASSERT_TRUE(cfg.base.has_value());

    const auto& fp =
        std::get<BaseConfig::FixedPosition>(cfg.base->mode);
    ASSERT_TRUE(std::holds_alternative<BaseConfig::FixedPosition::Lla>(
        fp.position));

    const auto& lla =
        std::get<BaseConfig::FixedPosition::Lla>(fp.position);
    EXPECT_DOUBLE_EQ(lla.latitude_deg, 52.2297);
    EXPECT_DOUBLE_EQ(lla.longitude_deg, 21.0122);
    EXPECT_DOUBLE_EQ(lla.height_m, 120.0);

    jp_gnss_hat_msgs::msg::GnssConfig restored{};
    RtkBridge::toMsg(cfg, restored);
    EXPECT_EQ(restored.rtk_base_type, 2);
    EXPECT_DOUBLE_EQ(restored.rtk_lla_latitude_deg,
                     original.rtk_lla_latitude_deg);
    EXPECT_DOUBLE_EQ(restored.rtk_lla_longitude_deg,
                     original.rtk_lla_longitude_deg);
    EXPECT_DOUBLE_EQ(restored.rtk_lla_height_m,
                     original.rtk_lla_height_m);
}


// --- fromYaml / toYaml round-trip ---

TEST(RtkYamlRoundTrip, BaseSurveyIn)
{
    const std::string yaml = R"(
mode: base
base:
  type: survey_in
  min_observation_time_s: 60
  required_accuracy_m: 2.0
)";

    const YAML::Node node = YAML::Load(yaml);
    const auto cfg = RtkBridge::fromYaml(node);

    EXPECT_EQ(cfg.mode, ERtkMode::Base);
    ASSERT_TRUE(cfg.base.has_value());
    const auto& si = std::get<BaseConfig::SurveyIn>(cfg.base->mode);
    EXPECT_EQ(si.minimumObservationTime_s, 60u);
    EXPECT_DOUBLE_EQ(si.requiredPositionAccuracy_m, 2.0);

    // Round-trip through YAML emitter
    YAML::Emitter out;
    out << YAML::BeginMap;
    RtkBridge::toYaml(out, cfg);
    out << YAML::EndMap;

    const YAML::Node reloaded = YAML::Load(out.c_str());
    const auto restored = RtkBridge::fromYaml(reloaded["rtk"]);

    EXPECT_EQ(restored.mode, cfg.mode);
    ASSERT_TRUE(restored.base.has_value());
    const auto& rSi = std::get<BaseConfig::SurveyIn>(restored.base->mode);
    EXPECT_EQ(rSi.minimumObservationTime_s, si.minimumObservationTime_s);
    EXPECT_DOUBLE_EQ(rSi.requiredPositionAccuracy_m,
                     si.requiredPositionAccuracy_m);
}

TEST(RtkYamlRoundTrip, BaseFixedEcef)
{
    const std::string yaml = R"(
mode: base
base:
  type: fixed_ecef
  x_m: 3856242.0
  y_m: 1456789.0
  z_m: 5021456.0
  position_accuracy_m: 0.01
)";

    const YAML::Node node = YAML::Load(yaml);
    const auto cfg = RtkBridge::fromYaml(node);

    ASSERT_TRUE(cfg.base.has_value());
    const auto& fp =
        std::get<BaseConfig::FixedPosition>(cfg.base->mode);
    const auto& ecef =
        std::get<BaseConfig::FixedPosition::Ecef>(fp.position);
    EXPECT_DOUBLE_EQ(ecef.x_m, 3856242.0);

    YAML::Emitter out;
    out << YAML::BeginMap;
    RtkBridge::toYaml(out, cfg);
    out << YAML::EndMap;

    const YAML::Node reloaded = YAML::Load(out.c_str());
    const auto restored = RtkBridge::fromYaml(reloaded["rtk"]);

    const auto& rFp =
        std::get<BaseConfig::FixedPosition>(restored.base->mode);
    const auto& rEcef =
        std::get<BaseConfig::FixedPosition::Ecef>(rFp.position);
    EXPECT_DOUBLE_EQ(rEcef.x_m, ecef.x_m);
    EXPECT_DOUBLE_EQ(rEcef.y_m, ecef.y_m);
    EXPECT_DOUBLE_EQ(rEcef.z_m, ecef.z_m);
    EXPECT_DOUBLE_EQ(rFp.positionAccuracy_m, fp.positionAccuracy_m);
}

TEST(RtkYamlRoundTrip, Rover)
{
    const std::string yaml = "mode: rover\n";

    const YAML::Node node = YAML::Load(yaml);
    const auto cfg = RtkBridge::fromYaml(node);

    EXPECT_EQ(cfg.mode, ERtkMode::Rover);
    EXPECT_FALSE(cfg.base.has_value());

    YAML::Emitter out;
    out << YAML::BeginMap;
    RtkBridge::toYaml(out, cfg);
    out << YAML::EndMap;

    const YAML::Node reloaded = YAML::Load(out.c_str());
    const auto restored = RtkBridge::fromYaml(reloaded["rtk"]);
    EXPECT_EQ(restored.mode, ERtkMode::Rover);
}

TEST(RtkYamlRoundTrip, BaseTinyCorrections)
{
    const auto cfg = RtkBridge::fromYaml(YAML::Load(
        "mode: base\nbase: {type: survey_in, corrections: tiny}"));
    ASSERT_TRUE(cfg.base.has_value());
    ASSERT_EQ(cfg.base->corrections, ERtkCorrections::Tiny);

    YAML::Emitter out;
    out << YAML::BeginMap;
    RtkBridge::toYaml(out, cfg);
    out << YAML::EndMap;

    const YAML::Node reloaded = YAML::Load(out.c_str());
    const auto restored = RtkBridge::fromYaml(reloaded["rtk"]);
    ASSERT_TRUE(restored.base.has_value());
    EXPECT_EQ(restored.base->corrections, ERtkCorrections::Tiny);
}

TEST(RtkMsgRoundTrip, BaseTinyCorrections)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.rtk_mode = static_cast<uint8_t>(ERtkMode::Base);
    msg.rtk_base_type = 0;
    msg.rtk_corrections = 1;

    const auto cfg = RtkBridge::fromMsg(msg);
    ASSERT_TRUE(cfg.base.has_value());
    EXPECT_EQ(cfg.base->corrections, ERtkCorrections::Tiny);

    jp_gnss_hat_msgs::msg::GnssConfig restored{};
    RtkBridge::toMsg(cfg, restored);
    EXPECT_EQ(restored.rtk_corrections, 1);
}


// --- validation ---

TEST(RtkYamlValidation, MissingModeThrows)
{
    EXPECT_THROW(RtkBridge::fromYaml(YAML::Load("base: {type: survey_in}")),
        std::runtime_error);
}

TEST(RtkYamlValidation, UnknownModeThrows)
{
    EXPECT_THROW(RtkBridge::fromYaml(YAML::Load("mode: Base")),
        std::runtime_error);
}

TEST(RtkYamlValidation, BaseWithoutBaseSectionThrows)
{
    EXPECT_THROW(RtkBridge::fromYaml(YAML::Load("mode: base")),
        std::runtime_error);
    EXPECT_THROW(RtkBridge::fromYaml(YAML::Load("mode: base\nbase:\n")),
        std::runtime_error);
}

TEST(RtkYamlValidation, BaseWithoutTypeThrows)
{
    EXPECT_THROW(RtkBridge::fromYaml(YAML::Load(
        "mode: base\nbase: {min_observation_time_s: 60}")),
        std::runtime_error);
}

TEST(RtkYamlValidation, UnknownBaseTypeThrows)
{
    EXPECT_THROW(RtkBridge::fromYaml(YAML::Load(
        "mode: base\nbase: {type: fixed_utm}")),
        std::runtime_error);
}

TEST(RtkYamlValidation, FixedEcefMissingCoordinateThrows)
{
    try
    {
        RtkBridge::fromYaml(YAML::Load(
            "mode: base\nbase: {type: fixed_ecef, x_m: 1.0, y_m: 2.0}"));
        FAIL() << "expected an error";
    }
    catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string(e.what()).find("rtk.base.z_m"),
            std::string::npos) << e.what();
    }
}

TEST(RtkYamlValidation, FixedLlaMissingHeightThrows)
{
    EXPECT_THROW(RtkBridge::fromYaml(YAML::Load(
        "mode: base\n"
        "base: {type: fixed_lla, latitude_deg: 52.0, longitude_deg: 21.0}")),
        std::runtime_error);
}

TEST(RtkYamlValidation, SurveyInDefaults)
{
    const auto cfg = RtkBridge::fromYaml(YAML::Load(
        "mode: base\nbase: {type: survey_in}"));
    ASSERT_TRUE(cfg.base.has_value());
    const auto& si = std::get<BaseConfig::SurveyIn>(cfg.base->mode);
    EXPECT_EQ(si.minimumObservationTime_s, 60u);
    EXPECT_DOUBLE_EQ(si.requiredPositionAccuracy_m, 2.0);
}

TEST(RtkYamlValidation, RoverIgnoresBaseSection)
{
    const auto cfg = RtkBridge::fromYaml(YAML::Load(
        "mode: rover\nbase: {type: survey_in}"));
    EXPECT_EQ(cfg.mode, ERtkMode::Rover);
    EXPECT_FALSE(cfg.base.has_value());
}

TEST(RtkYamlValidation, CorrectionsDefaultToFull)
{
    const auto cfg = RtkBridge::fromYaml(YAML::Load(
        "mode: base\nbase: {type: survey_in}"));
    ASSERT_TRUE(cfg.base.has_value());
    EXPECT_EQ(cfg.base->corrections, ERtkCorrections::Full);
}

TEST(RtkYamlValidation, RoverHasNoCorrectionsSet)
{
    const auto cfg = RtkBridge::fromYaml(YAML::Load(
        "mode: rover\nbase: {type: survey_in, corrections: tiny}"));
    EXPECT_FALSE(cfg.base.has_value());
}

TEST(RtkYamlValidation, UnknownCorrectionsThrows)
{
    try
    {
        RtkBridge::fromYaml(YAML::Load(
            "mode: base\nbase: {type: survey_in, corrections: msm5}"));
        FAIL() << "expected an error";
    }
    catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string(e.what()).find("rtk.base.corrections"),
            std::string::npos) << e.what();
    }
}

TEST(RtkMsgValidation, UnknownCorrectionsThrows)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.rtk_corrections = 2;

    msg.rtk_mode = static_cast<uint8_t>(ERtkMode::Base);
    EXPECT_THROW(RtkBridge::fromMsg(msg), std::runtime_error);

    msg.rtk_mode = static_cast<uint8_t>(ERtkMode::Rover);
    EXPECT_THROW(RtkBridge::fromMsg(msg), std::runtime_error);
}

TEST(RtkMsgValidation, UnknownModeThrows)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.rtk_mode = 2;
    EXPECT_THROW(RtkBridge::fromMsg(msg), std::runtime_error);
}

TEST(RtkMsgValidation, UnknownBaseTypeThrows)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.rtk_mode = static_cast<uint8_t>(ERtkMode::Base);
    msg.rtk_base_type = 3;
    EXPECT_THROW(RtkBridge::fromMsg(msg), std::runtime_error);
}


// --- corrections thread of a base ---

using Epoch = std::vector<std::vector<uint8_t>>;

// Hands out the epochs given to push() one by one, as gnsshat hands out each
// whole epoch of the base once; waits like gnsshat until the stop token.
class FakeBase final : public IBase
{
public:
    void push(const Epoch& epoch)
    {
        std::lock_guard lock(mutex_);
        epochs_.push_back(epoch);
        changed_.notify_all();
    }

    size_t waits() const
    {
        std::lock_guard lock(mutex_);
        return waits_;
    }

    size_t stoppedWaits() const
    {
        std::lock_guard lock(mutex_);
        return stoppedWaits_;
    }

    Epoch getCorrections() const override { return {}; }

    std::optional<Epoch> waitAndGetFreshCorrections(
        std::stop_token stop) const override
    {
        std::unique_lock lock(mutex_);
        ++waits_;
        if (!changed_.wait(lock, stop, [this] { return !epochs_.empty(); }))
        {
            ++stoppedWaits_;
            return std::nullopt;
        }
        Epoch epoch = std::move(epochs_.front());
        epochs_.pop_front();
        return epoch;
    }

    std::vector<uint8_t> getRtcm3Frame(const uint16_t) const override
    {
        return {};
    }

private:
    mutable std::mutex mutex_;
    mutable std::condition_variable_any changed_;
    mutable std::deque<Epoch> epochs_;
    mutable size_t waits_{0};
    mutable size_t stoppedWaits_{0};
};

class FakeRover final : public IRover
{
public:
    void applyCorrections(const Epoch&) override {}
};

class FakeRtk final : public IRtk
{
public:
    explicit FakeRtk(const ERtkMode mode) : mode_(mode) {}

    IBase* base() override { return mode_ == ERtkMode::Base ? &base_ : nullptr; }
    IRover* rover() override { return mode_ == ERtkMode::Rover ? &rover_ : nullptr; }

    FakeBase& fakeBase() { return base_; }

private:
    ERtkMode mode_;
    FakeBase base_;
    FakeRover rover_;
};

class RtkCorrectionsThread : public ::testing::Test
{
protected:
    static void SetUpTestSuite()
    {
        if (!rclcpp::ok())
            rclcpp::init(0, nullptr);
    }

    void SetUp() override
    {
        node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>(
            "rtk_bridge_under_test");
        listener_ = std::make_shared<rclcpp::Node>("rtk_corrections_listener");
        sub_ = listener_->create_subscription<
            jp_gnss_hat_msgs::msg::RtkCorrections>(kTopic, 10,
            [this](const jp_gnss_hat_msgs::msg::RtkCorrections::SharedPtr msg) {
                received_.push_back(*msg);
            });
        executor_.add_node(listener_);
    }

    static GnssConfig configFor(const ERtkMode mode)
    {
        GnssConfig config{};
        config.rtk = RtkConfig{.mode = mode};
        if (mode == ERtkMode::Base)
            config.rtk->base = RtkBaseConfig{.mode = BaseConfig::SurveyIn{}};
        return config;
    }

    // Spins the listener until `done` holds or `timeout` passes.
    template <typename Predicate>
    bool spinUntil(Predicate done, const std::chrono::milliseconds timeout)
    {
        const auto deadline = std::chrono::steady_clock::now() + timeout;
        while (!done() && std::chrono::steady_clock::now() < deadline)
            executor_.spin_some(std::chrono::milliseconds(10));
        return done();
    }

    static constexpr const char* kTopic = "/test_rtk/corrections";
    static constexpr std::chrono::milliseconds kTimeout{5000};

    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    rclcpp::Node::SharedPtr listener_;
    rclcpp::Subscription<jp_gnss_hat_msgs::msg::RtkCorrections>::SharedPtr sub_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::vector<jp_gnss_hat_msgs::msg::RtkCorrections> received_;
};

TEST_F(RtkCorrectionsThread, BasePublishesEveryEpochOnceUntilStopped)
{
    FakeRtk rtk(ERtkMode::Base);
    FakeBase& base = rtk.fakeBase();
    RtkBridge bridge(*node_, "gnss_link");
    ASSERT_TRUE(bridge.initialize(
        configFor(ERtkMode::Base), &rtk, kTopic, std::nullopt));
    node_->configure();
    node_->activate();
    ASSERT_TRUE(spinUntil([this] { return sub_->get_publisher_count() > 0; },
        kTimeout));

    bridge.startCorrectionsThread();

    const std::vector<Epoch> epochs{
        {{0xD3, 0x00, 0x01}, {0xD3, 0x00, 0x02}, {0xD3, 0x00, 0x03}},
        {{0xD3, 0x00, 0x04}},
        {{0xD3, 0x00, 0x05}, {0xD3, 0x00, 0x06}},
    };
    for (size_t i = 0; i < epochs.size(); ++i)
    {
        base.push(epochs[i]);
        ASSERT_TRUE(spinUntil(
            [this, i] { return received_.size() == i + 1; }, kTimeout))
            << "epoch " << i;
    }
    // Back in the wait for the next epoch, with nothing published meanwhile.
    ASSERT_TRUE(spinUntil(
        [&base, &epochs] { return base.waits() == epochs.size() + 1; },
        kTimeout));
    spinUntil([] { return false; }, std::chrono::milliseconds(200));

    ASSERT_EQ(received_.size(), epochs.size());
    for (size_t i = 0; i < epochs.size(); ++i)
    {
        EXPECT_EQ(received_[i].header.frame_id, "gnss_link");
        ASSERT_EQ(received_[i].frames.size(), epochs[i].size()) << "epoch " << i;
        for (size_t j = 0; j < epochs[i].size(); ++j)
            EXPECT_EQ(received_[i].frames[j].data, epochs[i][j]);
    }

    // Returns without a further epoch: the stop token ends the wait.
    bridge.stopCorrectionsThread();
    EXPECT_EQ(base.stoppedWaits(), 1u);

    base.push(epochs[0]);
    spinUntil([] { return false; }, std::chrono::milliseconds(200));
    EXPECT_EQ(received_.size(), epochs.size());
    EXPECT_EQ(base.waits(), epochs.size() + 1);
}

TEST_F(RtkCorrectionsThread, RoverStartsNoThread)
{
    FakeRtk rtk(ERtkMode::Rover);
    RtkBridge bridge(*node_, "gnss_link");
    ASSERT_TRUE(bridge.initialize(
        configFor(ERtkMode::Rover), &rtk, kTopic, std::nullopt));

    bridge.startCorrectionsThread();
    bridge.stopCorrectionsThread();
    EXPECT_EQ(rtk.fakeBase().waits(), 0u);
}

}  // JimmyPaputto::test
