/*
 * Jimmy Paputto 2026
 */

#include <algorithm>
#include <cstdio>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../src/Config.hpp"
#include "../src/Topics.hpp"


namespace JimmyPaputto::test
{

namespace fs = std::filesystem;

static const std::string kMinimalYaml = R"(
measurement_rate_hz: 5
publish_standard_topics: false
dynamic_model: automotive
timepulse:
  active: true
  fixed_pulse:
    frequency: 10
    pulse_width: 0.25
  polarity: rising
)";

static const std::string kFullYaml = R"(
measurement_rate_hz: 10
publish_standard_topics: true
save_to_flash: true
dynamic_model: stationary
timepulse:
  active: true
  fixed_pulse:
    frequency: 10
    pulse_width: 0.1
  pulse_when_no_fix:
    frequency: 1
    pulse_width: 0.5
  polarity: falling
geofencing:
  confidence_level: 4
  pio_pin_polarity: low_means_outside
  geofences:
    - lat: 52.2297
      lon: 21.0122
      radius: 50.0
    - lat: 51.1079
      lon: 17.0385
      radius: 100.0
navigation_filters:
  min_svs: 5
  min_cno_dbhz: 20
  min_elev_deg: -5
  fix_mode: 3d
  pdop_mask_x10: 250
  t_acc_mask_m: 300
rtk:
  mode: base
  base:
    type: survey_in
    min_observation_time_s: 120
    required_accuracy_m: 1.5
    corrections: tiny
)";

class TmpFile
{
public:
    explicit TmpFile(const std::string& content)
    :   path_(fs::temp_directory_path() /
              ("jp_gnss_test_" + std::to_string(counter_++) + ".yaml"))
    {
        std::ofstream out(path_);
        out << content;
    }

    ~TmpFile() { std::remove(path_.c_str()); }

    const std::string& path() const { return path_; }

private:
    std::string path_;
    static inline int counter_{0};
};

static void expectNavigationFiltersEq(
    const std::optional<GnssConfig::NavigationFilters>& actual,
    const std::optional<GnssConfig::NavigationFilters>& expected)
{
    ASSERT_EQ(actual.has_value(), expected.has_value());
    if (!expected)
        return;
    EXPECT_EQ(actual->minSvs, expected->minSvs);
    EXPECT_EQ(actual->maxSvs, expected->maxSvs);
    EXPECT_EQ(actual->minCno_dBHz, expected->minCno_dBHz);
    EXPECT_EQ(actual->minElev_deg, expected->minElev_deg);
    EXPECT_EQ(actual->nCnoThrs, expected->nCnoThrs);
    EXPECT_EQ(actual->cnoThrs_dBHz, expected->cnoThrs_dBHz);
    EXPECT_EQ(actual->fixMode, expected->fixMode);
    EXPECT_EQ(actual->pdopMask_x10, expected->pdopMask_x10);
    EXPECT_EQ(actual->tdopMask_x10, expected->tdopMask_x10);
    EXPECT_EQ(actual->pAccMask_m, expected->pAccMask_m);
    EXPECT_EQ(actual->tAccMask_m, expected->tAccMask_m);
}


// --- loadFromYaml ---

TEST(ConfigLoad, MinimalYaml)
{
    TmpFile file(kMinimalYaml);
    Config cfg;
    cfg.loadFromYaml(file.path());

    EXPECT_EQ(cfg.gnssConfig().measurementRate_Hz, 5);
    EXPECT_FALSE(cfg.publishStandardTopics());
    EXPECT_FALSE(cfg.gnssConfig().saveToFlash);
    EXPECT_EQ(cfg.gnssConfig().dynamicModel, EDynamicModel::Automotive);
    EXPECT_TRUE(cfg.gnssConfig().timepulsePinConfig.active);
    EXPECT_EQ(cfg.gnssConfig().timepulsePinConfig.fixedPulse.frequency, 10u);
    EXPECT_FLOAT_EQ(cfg.gnssConfig().timepulsePinConfig.fixedPulse.pulseWidth,
                    0.25f);
    EXPECT_FALSE(cfg.gnssConfig().timepulsePinConfig.pulseWhenNoFix.has_value());
    EXPECT_EQ(cfg.gnssConfig().timepulsePinConfig.polarity,
              ETimepulsePinPolarity::RisingEdgeAtTopOfSecond);
    EXPECT_FALSE(cfg.gnssConfig().geofencing.has_value());
    EXPECT_FALSE(cfg.gnssConfig().rtk.has_value());
    EXPECT_FALSE(cfg.gnssConfig().navigationFilters.has_value());
}

TEST(ConfigLoad, FullYaml)
{
    TmpFile file(kFullYaml);
    Config cfg;
    cfg.loadFromYaml(file.path());

    EXPECT_EQ(cfg.gnssConfig().measurementRate_Hz, 10);
    EXPECT_TRUE(cfg.publishStandardTopics());
    EXPECT_TRUE(cfg.gnssConfig().saveToFlash);
    EXPECT_EQ(cfg.gnssConfig().dynamicModel, EDynamicModel::Stationary);

    // Timepulse
    const auto& tp = cfg.gnssConfig().timepulsePinConfig;
    EXPECT_TRUE(tp.active);
    EXPECT_EQ(tp.fixedPulse.frequency, 10u);
    EXPECT_FLOAT_EQ(tp.fixedPulse.pulseWidth, 0.1f);
    ASSERT_TRUE(tp.pulseWhenNoFix.has_value());
    EXPECT_EQ(tp.pulseWhenNoFix->frequency, 1u);
    EXPECT_FLOAT_EQ(tp.pulseWhenNoFix->pulseWidth, 0.5f);
    EXPECT_EQ(tp.polarity,
              ETimepulsePinPolarity::FallingEdgeAtTopOfSecond);

    // Geofencing
    ASSERT_TRUE(cfg.gnssConfig().geofencing.has_value());
    const auto& geo = *cfg.gnssConfig().geofencing;
    EXPECT_EQ(geo.confidenceLevel, 4);
    ASSERT_TRUE(geo.pioPinPolarity.has_value());
    EXPECT_EQ(*geo.pioPinPolarity, EPioPinPolarity::LowMeansOutside);
    ASSERT_EQ(geo.geofences.size(), 2u);
    EXPECT_FLOAT_EQ(geo.geofences[0].lat, 52.2297f);
    EXPECT_FLOAT_EQ(geo.geofences[0].radius, 50.0f);
    EXPECT_FLOAT_EQ(geo.geofences[1].lon, 17.0385f);

    // RTK
    ASSERT_TRUE(cfg.gnssConfig().rtk.has_value());
    EXPECT_EQ(cfg.gnssConfig().rtk->mode, ERtkMode::Base);
    ASSERT_TRUE(cfg.gnssConfig().rtk->base.has_value());
    ASSERT_TRUE(std::holds_alternative<BaseConfig::SurveyIn>(
        cfg.gnssConfig().rtk->base->mode));
    const auto& si =
        std::get<BaseConfig::SurveyIn>(cfg.gnssConfig().rtk->base->mode);
    EXPECT_EQ(si.minimumObservationTime_s, 120u);
    EXPECT_DOUBLE_EQ(si.requiredPositionAccuracy_m, 1.5);
    EXPECT_EQ(cfg.gnssConfig().rtk->base->corrections, ERtkCorrections::Tiny);

    // Navigation filters: unset keys stay unset
    using FixMode = GnssConfig::NavigationFilters::FixMode;
    ASSERT_TRUE(cfg.gnssConfig().navigationFilters.has_value());
    const auto& nf = *cfg.gnssConfig().navigationFilters;
    EXPECT_EQ(nf.minSvs, std::optional<uint8_t>(5));
    EXPECT_FALSE(nf.maxSvs.has_value());
    EXPECT_EQ(nf.minCno_dBHz, std::optional<uint8_t>(20));
    EXPECT_EQ(nf.minElev_deg, std::optional<int8_t>(-5));
    EXPECT_FALSE(nf.nCnoThrs.has_value());
    EXPECT_FALSE(nf.cnoThrs_dBHz.has_value());
    EXPECT_EQ(nf.fixMode, std::optional<FixMode>(FixMode::Only3D));
    EXPECT_EQ(nf.pdopMask_x10, std::optional<uint16_t>(250));
    EXPECT_FALSE(nf.tdopMask_x10.has_value());
    EXPECT_FALSE(nf.pAccMask_m.has_value());
    EXPECT_EQ(nf.tAccMask_m, std::optional<uint16_t>(300));
}

TEST(ConfigLoad, MissingDynamicModelIsPortable)
{
    TmpFile file("measurement_rate_hz: 1\n");
    Config cfg;
    cfg.loadFromYaml(file.path());
    EXPECT_EQ(cfg.gnssConfig().dynamicModel, EDynamicModel::Portable);
}


// --- validation ---

static void expectLoadThrows(const std::string& yaml, const std::string& key)
{
    TmpFile file(yaml);
    Config cfg;
    try
    {
        cfg.loadFromYaml(file.path());
        ADD_FAILURE() << "expected an error mentioning '" << key << "'";
    }
    catch (const std::runtime_error& e)
    {
        EXPECT_NE(std::string(e.what()).find(key), std::string::npos)
            << "error does not mention '" << key << "': " << e.what();
    }
}

TEST(ConfigValidation, MissingTimepulseDisablesPin)
{
    TmpFile file("measurement_rate_hz: 5\n");
    Config cfg;
    ASSERT_NO_THROW(cfg.loadFromYaml(file.path()));
    EXPECT_FALSE(cfg.gnssConfig().timepulsePinConfig.active);
}

TEST(ConfigValidation, TimepulseSectionWithoutFixedPulseUsesDefaults)
{
    TmpFile file("timepulse:\n  polarity: falling\n");
    Config cfg;
    ASSERT_NO_THROW(cfg.loadFromYaml(file.path()));
    const auto& tp = cfg.gnssConfig().timepulsePinConfig;
    EXPECT_TRUE(tp.active);
    EXPECT_EQ(tp.fixedPulse.frequency, 1u);
    EXPECT_FLOAT_EQ(tp.fixedPulse.pulseWidth, 0.1f);
    EXPECT_FALSE(tp.pulseWhenNoFix.has_value());
    EXPECT_EQ(tp.polarity, ETimepulsePinPolarity::FallingEdgeAtTopOfSecond);
}

TEST(ConfigValidation, NullTimepulseSectionThrows)
{
    expectLoadThrows("timepulse:\n", "timepulse");
}

TEST(ConfigValidation, NonMapTopLevelThrows)
{
    TmpFile file("- just\n- a list\n");
    Config cfg;
    EXPECT_THROW(cfg.loadFromYaml(file.path()), std::runtime_error);
}

TEST(ConfigValidation, BadScalarNamesKey)
{
    expectLoadThrows("measurement_rate_hz: fast\n", "measurement_rate_hz");
    expectLoadThrows(
        "timepulse:\n  fixed_pulse:\n    frequency: often\n",
        "timepulse.fixed_pulse.frequency");
}

TEST(ConfigValidation, UnknownDynamicModelThrows)
{
    expectLoadThrows("dynamic_model: flying\n", "dynamic_model");
    expectLoadThrows("dynamic_model: Automotive\n", "dynamic_model");
}

TEST(ConfigValidation, NumericDynamicModelThrows)
{
    expectLoadThrows("dynamic_model: 4\n", "dynamic_model");
}

TEST(ConfigValidation, UnknownTimepulsePolarityThrows)
{
    expectLoadThrows("timepulse:\n  polarity: up\n", "timepulse.polarity");
}

TEST(ConfigValidation, UnknownPioPinPolarityThrows)
{
    expectLoadThrows(R"(
geofencing:
  pio_pin_polarity: high_means_inside
  geofences:
    - {lat: 52.0, lon: 21.0, radius: 10.0}
)", "geofencing.pio_pin_polarity");
}

TEST(ConfigValidation, FiveGeofencesThrow)
{
    expectLoadThrows(R"(
geofencing:
  confidence_level: 3
  geofences:
    - {lat: 52.0, lon: 21.0, radius: 10.0}
    - {lat: 52.1, lon: 21.0, radius: 10.0}
    - {lat: 52.2, lon: 21.0, radius: 10.0}
    - {lat: 52.3, lon: 21.0, radius: 10.0}
    - {lat: 52.4, lon: 21.0, radius: 10.0}
)", "geofencing.geofences");
}

TEST(ConfigValidation, FourGeofencesLoad)
{
    TmpFile file(R"(
geofencing:
  geofences:
    - {lat: 52.0, lon: 21.0, radius: 10.0}
    - {lat: 52.1, lon: 21.0, radius: 10.0}
    - {lat: 52.2, lon: 21.0, radius: 10.0}
    - {lat: 52.3, lon: 21.0, radius: 10.0}
)");
    Config cfg;
    ASSERT_NO_THROW(cfg.loadFromYaml(file.path()));
    ASSERT_TRUE(cfg.gnssConfig().geofencing.has_value());
    EXPECT_EQ(cfg.gnssConfig().geofencing->geofences.size(), 4u);
}

TEST(ConfigValidation, GeofenceMissingRadiusThrows)
{
    expectLoadThrows(R"(
geofencing:
  geofences:
    - {lat: 52.0, lon: 21.0}
)", "geofencing.geofences[0].radius");
}

TEST(ConfigValidation, RtkBaseWithoutBaseSectionThrows)
{
    expectLoadThrows("rtk:\n  mode: base\n", "rtk.base");
}

TEST(ConfigValidation, RtkUnknownBaseTypeThrows)
{
    expectLoadThrows(
        "rtk:\n  mode: base\n  base:\n    type: fixed_utm\n",
        "rtk.base.type");
}

TEST(ConfigValidation, RtkUnknownModeThrows)
{
    expectLoadThrows("rtk:\n  mode: moving_base\n", "rtk.mode");
}

TEST(ConfigValidation, NavigationFiltersBadValuesThrow)
{
    expectLoadThrows("navigation_filters:\n", "navigation_filters");
    expectLoadThrows("navigation_filters:\n  fix_mode: 4d\n",
        "navigation_filters.fix_mode");
    expectLoadThrows("navigation_filters:\n  min_svs: 300\n",
        "navigation_filters.min_svs");
    expectLoadThrows("navigation_filters:\n  min_elev_deg: -200\n",
        "navigation_filters.min_elev_deg");
}

// Ranges are gnsshat's job (checked in start()), not the YAML loader's.
TEST(ConfigValidation, NavigationFiltersRangesLeftToGnsshat)
{
    TmpFile file("navigation_filters:\n  min_svs: 1\n  max_svs: 40\n");
    Config cfg;
    ASSERT_NO_THROW(cfg.loadFromYaml(file.path()));
    ASSERT_TRUE(cfg.gnssConfig().navigationFilters.has_value());
    EXPECT_EQ(cfg.gnssConfig().navigationFilters->minSvs,
              std::optional<uint8_t>(1));
    EXPECT_FALSE(checkNavigationFilters(cfg.gnssConfig().navigationFilters));
}

TEST(ConfigValidation, FailedLoadKeepsPreviousConfig)
{
    TmpFile good("node_id: rover\n");
    Config cfg;
    cfg.loadFromYaml(good.path());

    TmpFile bad("node_id: other\nrtk:\n  mode: base\n");
    EXPECT_THROW(cfg.loadFromYaml(bad.path()), std::runtime_error);
    EXPECT_EQ(cfg.nodeId(), "rover");
    EXPECT_FALSE(cfg.gnssConfig().rtk.has_value());
}

TEST(ConfigValidation, MsgWithFiveGeofencesThrows)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.geofencing_enabled = true;
    msg.geofences.resize(5);
    Config cfg;
    EXPECT_THROW(cfg.fromMsg(msg), std::runtime_error);
}

TEST(ConfigValidation, MsgWithInvalidPolarityThrows)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.timepulse_polarity = 2;
    Config cfg;
    EXPECT_THROW(cfg.fromMsg(msg), std::runtime_error);

    msg.timepulse_polarity = 1;
    msg.geofencing_enabled = true;
    msg.geofences.resize(1);
    msg.geofencing_has_pio_pin_polarity = true;
    msg.geofencing_pio_pin_polarity = 7;
    EXPECT_THROW(cfg.fromMsg(msg), std::runtime_error);
}

TEST(ConfigValidation, MsgWithInvalidDynamicModelThrows)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.timepulse_polarity = 1;
    msg.dynamic_model = 1;
    Config cfg;
    EXPECT_THROW(cfg.fromMsg(msg), std::runtime_error);

    msg.dynamic_model = 99;
    EXPECT_THROW(cfg.fromMsg(msg), std::runtime_error);

    msg.dynamic_model =
        jp_gnss_hat_msgs::msg::GnssConfig::DYNAMIC_MODEL_AUTOMOTIVE;
    cfg.fromMsg(msg);
    EXPECT_EQ(cfg.gnssConfig().dynamicModel, EDynamicModel::Automotive);
}

TEST(ConfigValidation, MsgWithInvalidRtkThrows)
{
    jp_gnss_hat_msgs::msg::GnssConfig msg{};
    msg.timepulse_polarity = 1;
    msg.rtk_enabled = true;
    msg.rtk_mode = static_cast<uint8_t>(ERtkMode::Base);
    msg.rtk_base_type = 3;
    Config cfg;
    EXPECT_THROW(cfg.fromMsg(msg), std::runtime_error);
}


// --- shipped configs ---

TEST(ConfigShipped, NoTimepulseExampleDisablesPin)
{
    const fs::path path = fs::path(JP_GNSS_HAT_SOURCE_DIR) /
        "config" / "examples" / "config_no_timepulse.yaml";
    Config cfg;
    ASSERT_NO_THROW(cfg.loadFromYaml(path.string()));
    EXPECT_FALSE(cfg.gnssConfig().timepulsePinConfig.active);
}

TEST(ConfigShipped, AllConfigsLoadWithinEveryHatRate)
{
    // Lowest limit with all constellations: the RTK HAT takes up to 7 Hz.
    constexpr uint16_t maxRateOnEveryHat_Hz = 7;
    const fs::path root = fs::path(JP_GNSS_HAT_SOURCE_DIR) / "config";
    size_t loaded = 0;
    for (const auto& dir : {root, root / "examples"})
    {
        for (const auto& entry : fs::directory_iterator(dir))
        {
            if (entry.path().extension() != ".yaml")
                continue;
            SCOPED_TRACE(entry.path().string());
            Config cfg;
            EXPECT_NO_THROW(cfg.loadFromYaml(entry.path().string()));
            EXPECT_LE(cfg.gnssConfig().measurementRate_Hz,
                maxRateOnEveryHat_Hz);
            ++loaded;
        }
    }
    EXPECT_GE(loaded, 6u);
}

TEST(ConfigShipped, NoUnknownKeys)
{
    const fs::path root = fs::path(JP_GNSS_HAT_SOURCE_DIR) / "config";
    for (const auto& dir : {root, root / "examples"})
    {
        for (const auto& entry : fs::directory_iterator(dir))
        {
            if (entry.path().extension() != ".yaml")
                continue;
            SCOPED_TRACE(entry.path().string());
            Config cfg;
            EXPECT_TRUE(cfg.loadFromYaml(entry.path().string()).empty());
        }
    }
}


// --- saveToYaml / loadFromYaml round-trip ---

TEST(ConfigRoundTrip, SaveLoadMinimal)
{
    TmpFile src(kMinimalYaml);
    Config original;
    original.loadFromYaml(src.path());

    TmpFile dst("");
    original.saveToYaml(dst.path());

    Config reloaded;
    reloaded.loadFromYaml(dst.path());

    EXPECT_EQ(reloaded.gnssConfig().measurementRate_Hz,
              original.gnssConfig().measurementRate_Hz);
    EXPECT_EQ(reloaded.publishStandardTopics(),
              original.publishStandardTopics());
    EXPECT_EQ(reloaded.gnssConfig().dynamicModel,
              original.gnssConfig().dynamicModel);
    EXPECT_EQ(reloaded.gnssConfig().saveToFlash,
              original.gnssConfig().saveToFlash);
    EXPECT_EQ(reloaded.gnssConfig().timepulsePinConfig.fixedPulse.frequency,
              original.gnssConfig().timepulsePinConfig.fixedPulse.frequency);
}

TEST(ConfigRoundTrip, SaveToMissingDirectoryThrows)
{
    Config cfg;
    EXPECT_THROW(cfg.saveToYaml("/nonexistent-jp-gnss-dir/config.yaml"),
        std::runtime_error);
}

TEST(ConfigRoundTrip, SaveReplacesSymlinkTargetAndKeepsMode)
{
    TmpFile target(kMinimalYaml);
    Config cfg;
    cfg.loadFromYaml(target.path());
    cfg.gnssConfig().measurementRate_Hz = 7;

    const auto mode = fs::perms::owner_read | fs::perms::owner_write |
        fs::perms::group_read;
    fs::permissions(target.path(), mode);
    const fs::path link = target.path() + ".link";
    fs::create_symlink(target.path(), link);

    cfg.saveToYaml(link.string());

    EXPECT_TRUE(fs::is_symlink(link));
    EXPECT_EQ(fs::status(target.path()).permissions() & fs::perms::mask, mode);
    EXPECT_FALSE(fs::exists(target.path() + ".tmp"));

    Config reloaded;
    reloaded.loadFromYaml(target.path());
    EXPECT_EQ(reloaded.gnssConfig().measurementRate_Hz, 7);
    fs::remove(link);
}

TEST(ConfigRoundTrip, SaveLoadFull)
{
    TmpFile src(kFullYaml);
    Config original;
    original.loadFromYaml(src.path());

    TmpFile dst("");
    original.saveToYaml(dst.path());

    Config reloaded;
    reloaded.loadFromYaml(dst.path());

    const auto& o = original.gnssConfig();
    const auto& r = reloaded.gnssConfig();

    EXPECT_EQ(r.measurementRate_Hz, o.measurementRate_Hz);
    EXPECT_EQ(r.dynamicModel, o.dynamicModel);
    EXPECT_EQ(reloaded.publishStandardTopics(),
              original.publishStandardTopics());
    EXPECT_EQ(r.saveToFlash, o.saveToFlash);

    // Timepulse
    EXPECT_EQ(r.timepulsePinConfig.active, o.timepulsePinConfig.active);
    EXPECT_EQ(r.timepulsePinConfig.fixedPulse.frequency,
              o.timepulsePinConfig.fixedPulse.frequency);
    EXPECT_FLOAT_EQ(r.timepulsePinConfig.fixedPulse.pulseWidth,
                    o.timepulsePinConfig.fixedPulse.pulseWidth);
    ASSERT_EQ(r.timepulsePinConfig.pulseWhenNoFix.has_value(),
              o.timepulsePinConfig.pulseWhenNoFix.has_value());
    if (o.timepulsePinConfig.pulseWhenNoFix)
    {
        EXPECT_EQ(r.timepulsePinConfig.pulseWhenNoFix->frequency,
                  o.timepulsePinConfig.pulseWhenNoFix->frequency);
        EXPECT_FLOAT_EQ(r.timepulsePinConfig.pulseWhenNoFix->pulseWidth,
                        o.timepulsePinConfig.pulseWhenNoFix->pulseWidth);
    }
    EXPECT_EQ(r.timepulsePinConfig.polarity, o.timepulsePinConfig.polarity);

    // Geofencing
    ASSERT_EQ(r.geofencing.has_value(), o.geofencing.has_value());
    EXPECT_EQ(r.geofencing->confidenceLevel, o.geofencing->confidenceLevel);
    ASSERT_EQ(r.geofencing->pioPinPolarity.has_value(),
              o.geofencing->pioPinPolarity.has_value());
    if (o.geofencing->pioPinPolarity)
    {
        EXPECT_EQ(*r.geofencing->pioPinPolarity,
                  *o.geofencing->pioPinPolarity);
    }
    ASSERT_EQ(r.geofencing->geofences.size(), o.geofencing->geofences.size());
    for (size_t i = 0; i < o.geofencing->geofences.size(); ++i)
    {
        EXPECT_FLOAT_EQ(r.geofencing->geofences[i].lat,
                        o.geofencing->geofences[i].lat);
        EXPECT_FLOAT_EQ(r.geofencing->geofences[i].lon,
                        o.geofencing->geofences[i].lon);
        EXPECT_FLOAT_EQ(r.geofencing->geofences[i].radius,
                        o.geofencing->geofences[i].radius);
    }

    // RTK
    ASSERT_EQ(r.rtk.has_value(), o.rtk.has_value());
    EXPECT_EQ(r.rtk->mode, o.rtk->mode);
    ASSERT_EQ(r.rtk->base.has_value(), o.rtk->base.has_value());
    ASSERT_TRUE(std::holds_alternative<BaseConfig::SurveyIn>(
        r.rtk->base->mode));
    const auto& rSi =
        std::get<BaseConfig::SurveyIn>(r.rtk->base->mode);
    const auto& oSi =
        std::get<BaseConfig::SurveyIn>(o.rtk->base->mode);
    EXPECT_EQ(rSi.minimumObservationTime_s, oSi.minimumObservationTime_s);
    EXPECT_DOUBLE_EQ(rSi.requiredPositionAccuracy_m,
                     oSi.requiredPositionAccuracy_m);
    EXPECT_EQ(r.rtk->base->corrections, ERtkCorrections::Tiny);

    expectNavigationFiltersEq(r.navigationFilters, o.navigationFilters);
}


// --- toMsg / fromMsg round-trip ---

TEST(ConfigMsgRoundTrip, FullConfig)
{
    TmpFile src(kFullYaml);
    Config original;
    original.loadFromYaml(src.path());

    auto msg = original.toMsg();

    Config restored;
    restored.fromMsg(msg);

    const auto& o = original.gnssConfig();
    const auto& r = restored.gnssConfig();

    EXPECT_EQ(r.measurementRate_Hz, o.measurementRate_Hz);
    EXPECT_EQ(r.dynamicModel, o.dynamicModel);
    EXPECT_EQ(restored.publishStandardTopics(),
              original.publishStandardTopics());
    EXPECT_EQ(r.saveToFlash, o.saveToFlash);

    EXPECT_EQ(r.timepulsePinConfig.active, o.timepulsePinConfig.active);
    EXPECT_EQ(r.timepulsePinConfig.fixedPulse.frequency,
              o.timepulsePinConfig.fixedPulse.frequency);
    EXPECT_EQ(r.timepulsePinConfig.polarity, o.timepulsePinConfig.polarity);

    ASSERT_EQ(r.timepulsePinConfig.pulseWhenNoFix.has_value(),
              o.timepulsePinConfig.pulseWhenNoFix.has_value());

    ASSERT_EQ(r.geofencing.has_value(), o.geofencing.has_value());
    EXPECT_EQ(r.geofencing->confidenceLevel, o.geofencing->confidenceLevel);
    ASSERT_EQ(r.geofencing->geofences.size(), o.geofencing->geofences.size());

    ASSERT_EQ(r.rtk.has_value(), o.rtk.has_value());
    EXPECT_EQ(r.rtk->mode, o.rtk->mode);
    ASSERT_TRUE(r.rtk->base.has_value());
    EXPECT_EQ(r.rtk->base->corrections, ERtkCorrections::Tiny);

    expectNavigationFiltersEq(r.navigationFilters, o.navigationFilters);
}

TEST(ConfigMsgRoundTrip, MinimalConfig)
{
    TmpFile src(kMinimalYaml);
    Config original;
    original.loadFromYaml(src.path());

    auto msg = original.toMsg();

    Config restored;
    restored.fromMsg(msg);

    EXPECT_EQ(restored.gnssConfig().measurementRate_Hz,
              original.gnssConfig().measurementRate_Hz);
    EXPECT_FALSE(restored.gnssConfig().geofencing.has_value());
    EXPECT_FALSE(restored.gnssConfig().rtk.has_value());
    EXPECT_FALSE(restored.gnssConfig().navigationFilters.has_value());
}


// --- dynamicModelName ---

TEST(ConfigDynamicModel, KnownModels)
{
    EXPECT_STREQ(Config::dynamicModelName(EDynamicModel::Portable),
                 "portable");
    EXPECT_STREQ(Config::dynamicModelName(EDynamicModel::Stationary),
                 "stationary");
    EXPECT_STREQ(Config::dynamicModelName(EDynamicModel::Airborne1G),
                 "airborne_1g");
    EXPECT_STREQ(Config::dynamicModelName(EDynamicModel::Escooter),
                 "escooter");
}

TEST(ConfigDynamicModel, UnknownModel)
{
    EXPECT_STREQ(Config::dynamicModelName(static_cast<EDynamicModel>(255)),
                 "unknown");
}

TEST(ConfigDynamicModel, EveryModelSavesItsNameAndLoadsBack)
{
    for (const auto model : {EDynamicModel::Portable,
            EDynamicModel::Stationary, EDynamicModel::Pedestrian,
            EDynamicModel::Automotive, EDynamicModel::Sea,
            EDynamicModel::Airborne1G, EDynamicModel::Airborne2G,
            EDynamicModel::Airborne4G, EDynamicModel::Wrist,
            EDynamicModel::Bike, EDynamicModel::Mower,
            EDynamicModel::Escooter})
    {
        Config original;
        original.gnssConfig().dynamicModel = model;
        TmpFile file("");
        original.saveToYaml(file.path());

        std::ifstream in(file.path());
        const std::string saved{std::istreambuf_iterator<char>(in),
            std::istreambuf_iterator<char>()};
        EXPECT_NE(saved.find(std::string("dynamic_model: ")
            + Config::dynamicModelName(model)), std::string::npos) << saved;

        Config reloaded;
        reloaded.loadFromYaml(file.path());
        EXPECT_EQ(reloaded.gnssConfig().dynamicModel, model);
    }
}


// --- node_id ---

static const std::string kYamlWithNodeId = R"(
node_id: "rover"
measurement_rate_hz: 5
publish_standard_topics: false
dynamic_model: automotive
timepulse:
  active: true
  fixed_pulse:
    frequency: 10
    pulse_width: 0.25
  polarity: rising
)";

TEST(ConfigNodeId, LoadsNodeIdFromYaml)
{
    TmpFile file(kYamlWithNodeId);
    Config cfg;
    cfg.loadFromYaml(file.path());
    EXPECT_EQ(cfg.nodeId(), "rover");
}

TEST(ConfigNodeId, MissingNodeIdDefaultsToEmpty)
{
    TmpFile file(kMinimalYaml);
    Config cfg;
    cfg.loadFromYaml(file.path());
    EXPECT_TRUE(cfg.nodeId().empty());
}

TEST(ConfigNodeId, ReadNodeIdStaticHelper)
{
    TmpFile file(kYamlWithNodeId);
    EXPECT_EQ(Config::readNodeId(file.path()), "rover");
}

TEST(ConfigNodeId, ReadNodeIdMissingField)
{
    TmpFile file(kMinimalYaml);
    EXPECT_TRUE(Config::readNodeId(file.path()).empty());
}

TEST(ConfigNodeId, ReadNodeIdBadPath)
{
    EXPECT_TRUE(Config::readNodeId("/nonexistent/path.yaml").empty());
}

TEST(ConfigNodeId, SaveLoadRoundTrip)
{
    TmpFile src(kYamlWithNodeId);
    Config original;
    original.loadFromYaml(src.path());

    TmpFile dst("");
    original.saveToYaml(dst.path());

    Config reloaded;
    reloaded.loadFromYaml(dst.path());
    EXPECT_EQ(reloaded.nodeId(), "rover");
}

TEST(ConfigNodeId, EmptyNodeIdNotSaved)
{
    TmpFile src(kMinimalYaml);
    Config cfg;
    cfg.loadFromYaml(src.path());

    TmpFile dst("");
    cfg.saveToYaml(dst.path());

    // Verify node_id key not present in the output
    std::ifstream in(dst.path());
    std::string content((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
    EXPECT_EQ(content.find("node_id"), std::string::npos);
}


// --- frame_id ---

TEST(ConfigFrameId, DefaultsToGnssLink)
{
    TmpFile file(kMinimalYaml);
    Config cfg;
    cfg.loadFromYaml(file.path());
    EXPECT_EQ(cfg.frameId(), "gnss_link");
}

TEST(ConfigFrameId, LoadsAndSavesFrameId)
{
    TmpFile src(kMinimalYaml + "frame_id: gps_antenna\n");
    Config original;
    original.loadFromYaml(src.path());
    EXPECT_EQ(original.frameId(), "gps_antenna");

    TmpFile dst("");
    original.saveToYaml(dst.path());

    Config reloaded;
    reloaded.loadFromYaml(dst.path());
    EXPECT_EQ(reloaded.frameId(), "gps_antenna");
}

TEST(ConfigFrameId, RejectsNamesTfCannotUse)
{
    for (const std::string value : {"\"\"", "\"/gnss_link\"", "\"L1 GNSS HAT\""})
    {
        TmpFile file(kMinimalYaml + "frame_id: " + value + "\n");
        Config cfg;
        EXPECT_THROW(cfg.loadFromYaml(file.path()), std::runtime_error)
            << "frame_id: " << value;
    }
}


// --- rtk.ntrip ---

static const std::string kRoverNtripYaml = R"(
measurement_rate_hz: 1
rtk:
  mode: rover
  ntrip:
    host: caster.example.com
    port: 8080
    mountpoint: VRS_RTCM32
    username: user
    password: "0123"
    gga_interval_s: 5
)";

TEST(ConfigNtrip, RoverLoadsAllKeys)
{
    TmpFile file(kRoverNtripYaml);
    Config cfg;
    cfg.loadFromYaml(file.path());

    ASSERT_TRUE(cfg.ntrip().has_value());
    const auto& ntrip = *cfg.ntrip();
    EXPECT_EQ(ntrip.host, "caster.example.com");
    EXPECT_EQ(ntrip.port, 8080);
    EXPECT_EQ(ntrip.mountpoint, "VRS_RTCM32");
    EXPECT_EQ(ntrip.username, "user");
    EXPECT_EQ(ntrip.password, "0123");
    EXPECT_EQ(ntrip.ggaInterval_s, 5u);
}

TEST(ConfigNtrip, Defaults)
{
    TmpFile file(
        "rtk:\n  mode: rover\n  ntrip:\n    host: h\n    mountpoint: M\n");
    Config cfg;
    cfg.loadFromYaml(file.path());

    ASSERT_TRUE(cfg.ntrip().has_value());
    EXPECT_EQ(cfg.ntrip()->port, 2101);
    EXPECT_EQ(cfg.ntrip()->ggaInterval_s, 10u);
    EXPECT_TRUE(cfg.ntrip()->username.empty());
    EXPECT_TRUE(cfg.ntrip()->password.empty());
}

TEST(ConfigNtrip, AbsentWithoutSection)
{
    TmpFile rover("rtk:\n  mode: rover\n");
    Config cfg;
    cfg.loadFromYaml(rover.path());
    EXPECT_FALSE(cfg.ntrip().has_value());

    TmpFile noRtk(kMinimalYaml);
    cfg.loadFromYaml(noRtk.path());
    EXPECT_FALSE(cfg.ntrip().has_value());
}

TEST(ConfigNtrip, InvalidSectionsThrow)
{
    expectLoadThrows("rtk:\n  mode: rover\n  ntrip:\n", "rtk.ntrip");
    expectLoadThrows("rtk:\n  mode: rover\n  ntrip:\n    mountpoint: M\n",
        "rtk.ntrip.host");
    expectLoadThrows("rtk:\n  mode: rover\n  ntrip:\n    host: h\n",
        "rtk.ntrip.mountpoint");
    expectLoadThrows(
        "rtk:\n  mode: rover\n  ntrip:\n    host: \"\"\n    mountpoint: M\n",
        "rtk.ntrip.host");
    expectLoadThrows(
        "rtk:\n  mode: rover\n  ntrip:\n    host: h\n    mountpoint: M\n"
        "    port: 0\n",
        "rtk.ntrip.port");
    expectLoadThrows(
        "rtk:\n  mode: rover\n  ntrip:\n    host: h\n    mountpoint: M\n"
        "    port: 70000\n",
        "rtk.ntrip.port");
}

TEST(ConfigNtrip, SaveLoadRoundTrip)
{
    TmpFile src(kRoverNtripYaml);
    Config original;
    original.loadFromYaml(src.path());

    TmpFile dst("");
    original.saveToYaml(dst.path());

    Config reloaded;
    reloaded.loadFromYaml(dst.path());
    EXPECT_EQ(reloaded.ntrip(), original.ntrip());
}

// GnssConfig has no NTRIP fields, so get_config never carries the password;
// set_config keeps the NTRIP settings the node already has.
TEST(ConfigNtrip, NotInMsg)
{
    TmpFile src(kRoverNtripYaml);
    Config original;
    original.loadFromYaml(src.path());

    Config restored;
    restored.fromMsg(original.toMsg());
    EXPECT_FALSE(restored.ntrip().has_value());
}


// --- constellations ---

static void expectConstellationsEq(
    const std::optional<GnssConfig::Constellations>& actual,
    const std::optional<GnssConfig::Constellations>& expected)
{
    ASSERT_EQ(actual.has_value(), expected.has_value());
    if (!expected)
        return;
    EXPECT_EQ(actual->gps, expected->gps);
    EXPECT_EQ(actual->galileo, expected->galileo);
    EXPECT_EQ(actual->beidou, expected->beidou);
    EXPECT_EQ(actual->glonass, expected->glonass);
    EXPECT_EQ(actual->qzss, expected->qzss);
    EXPECT_EQ(actual->sbas, expected->sbas);
}

static const std::string kConstellationsYaml = kMinimalYaml + R"(
constellations:
  beidou: false
  glonass: false
)";

TEST(ConfigConstellations, AbsentMeansAllOfTheHat)
{
    TmpFile src(kMinimalYaml);
    Config original;
    original.loadFromYaml(src.path());
    EXPECT_FALSE(original.gnssConfig().constellations.has_value());

    const auto msg = original.toMsg();
    EXPECT_FALSE(msg.has_constellations);
    Config restored;
    restored.fromMsg(msg);
    EXPECT_FALSE(restored.gnssConfig().constellations.has_value());

    TmpFile dst("");
    original.saveToYaml(dst.path());
    std::ifstream in(dst.path());
    const std::string content((std::istreambuf_iterator<char>(in)),
                              std::istreambuf_iterator<char>());
    EXPECT_EQ(content.find("constellations"), std::string::npos);
}

TEST(ConfigConstellations, KeyLeftOutStaysOn)
{
    TmpFile file(kConstellationsYaml);
    Config cfg;
    cfg.loadFromYaml(file.path());

    expectConstellationsEq(cfg.gnssConfig().constellations,
        GnssConfig::Constellations{.beidou = false, .glonass = false});
}

TEST(ConfigConstellations, SaveLoadRoundTrip)
{
    TmpFile src(kConstellationsYaml);
    Config original;
    original.loadFromYaml(src.path());

    TmpFile dst("");
    original.saveToYaml(dst.path());

    Config reloaded;
    reloaded.loadFromYaml(dst.path());
    expectConstellationsEq(reloaded.gnssConfig().constellations,
        original.gnssConfig().constellations);
}

TEST(ConfigConstellations, MsgRoundTrip)
{
    TmpFile src(kConstellationsYaml);
    Config original;
    original.loadFromYaml(src.path());

    const auto msg = original.toMsg();
    EXPECT_TRUE(msg.has_constellations);
    EXPECT_TRUE(msg.constellations.gps);
    EXPECT_FALSE(msg.constellations.beidou);
    EXPECT_FALSE(msg.constellations.glonass);

    Config restored;
    restored.fromMsg(msg);
    expectConstellationsEq(restored.gnssConfig().constellations,
        original.gnssConfig().constellations);
}

// Which systems a HAT accepts is gnsshat's job (checked in start()).
TEST(ConfigConstellations, ChoiceLeftToGnsshat)
{
    TmpFile file(kMinimalYaml + "constellations:\n  gps: false\n");
    Config cfg;
    ASSERT_NO_THROW(cfg.loadFromYaml(file.path()));
    ASSERT_TRUE(cfg.gnssConfig().constellations.has_value());
    EXPECT_FALSE(cfg.gnssConfig().constellations->gps);
    EXPECT_TRUE(cfg.gnssConfig().constellations->sbas);
}

TEST(ConfigConstellations, BadValuesThrow)
{
    expectLoadThrows("constellations:\n", "constellations");
    expectLoadThrows("constellations:\n  gps: maybe\n", "constellations.gps");
}


// --- node_id ---

TEST(ConfigNodeId, ValidNames)
{
    EXPECT_TRUE(Config::isValidNodeId(""));
    EXPECT_TRUE(Config::isValidNodeId("rover"));
    EXPECT_TRUE(Config::isValidNodeId("Base_2"));
}

TEST(ConfigNodeId, InvalidNames)
{
    EXPECT_FALSE(Config::isValidNodeId("2rover"));
    EXPECT_FALSE(Config::isValidNodeId("_rover"));
    EXPECT_FALSE(Config::isValidNodeId("rtk-base"));
    EXPECT_FALSE(Config::isValidNodeId("rtk base"));
    EXPECT_FALSE(Config::isValidNodeId("rover/1"));
}

TEST(ConfigNodeId, InvalidNodeIdInYamlThrows)
{
    TmpFile tmp("node_id: \"rtk-base\"\n" + kMinimalYaml);
    Config cfg;
    EXPECT_THROW(cfg.loadFromYaml(tmp.path()), std::runtime_error);
}

TEST(ConfigNodeId, SaveNodeIdKeepsTheRest)
{
    TmpFile tmp(kFullYaml);
    Config::saveNodeId(tmp.path(), "rover");

    EXPECT_EQ(Config::readNodeId(tmp.path()), "rover");
    Config cfg;
    cfg.loadFromYaml(tmp.path());
    EXPECT_EQ(cfg.nodeId(), "rover");
    EXPECT_EQ(cfg.gnssConfig().measurementRate_Hz, 10);
    ASSERT_TRUE(cfg.gnssConfig().geofencing.has_value());
    EXPECT_EQ(cfg.gnssConfig().geofencing->geofences.size(), 2u);
}

TEST(ConfigNodeId, SaveEmptyNodeIdRemovesTheKey)
{
    TmpFile tmp("node_id: rover\n" + kMinimalYaml);
    Config::saveNodeId(tmp.path(), "");

    std::ifstream in(tmp.path());
    const std::string content((std::istreambuf_iterator<char>(in)),
        std::istreambuf_iterator<char>());
    EXPECT_EQ(content.find("node_id"), std::string::npos);
    EXPECT_EQ(Config::readNodeId(tmp.path()), "");
}

// --- unknown keys ---

static std::vector<std::string> sorted(std::vector<std::string> keys)
{
    std::ranges::sort(keys);
    return keys;
}

TEST(ConfigUnknownKeys, MisspeltKeysAreReportedAndIgnored)
{
    TmpFile file(R"(
measurment_rate_hz: 5
navigation_filter:
  min_svs: 5
timepulse:
  active: true
  fixed_pulse:
    frequncy: 2
geofencing:
  geofences:
    - lat: 52.0
      lon: 21.0
      radius: 50.0
      radus: 10.0
rtk:
  mode: rover
  ntrip:
    host: h
    mountpoint: M
    pasword: p
)");
    Config cfg;
    const auto unknownKeys = cfg.loadFromYaml(file.path());

    EXPECT_EQ(sorted(unknownKeys), sorted({
        "measurment_rate_hz",
        "navigation_filter",
        "timepulse.fixed_pulse.frequncy",
        "geofencing.geofences[0].radus",
        "rtk.ntrip.pasword"}));
    EXPECT_EQ(cfg.gnssConfig().measurementRate_Hz, 1);
    EXPECT_FALSE(cfg.gnssConfig().navigationFilters.has_value());
    EXPECT_EQ(cfg.gnssConfig().timepulsePinConfig.fixedPulse.frequency, 1u);
}

TEST(ConfigUnknownKeys, EveryKeyIsKnown)
{
    TmpFile src(R"(
node_id: rover
measurement_rate_hz: 5
publish_standard_topics: true
frame_id: gnss_link
save_to_flash: false
dynamic_model: automotive
timepulse:
  active: true
  fixed_pulse:
    frequency: 1
    pulse_width: 0.1
  pulse_when_no_fix:
    frequency: 1
    pulse_width: 0.1
  polarity: rising
geofencing:
  confidence_level: 3
  pio_pin_polarity: low_means_inside
  geofences:
    - lat: 52.0
      lon: 21.0
      radius: 50.0
navigation_filters:
  min_svs: 4
  max_svs: 32
  min_cno_dbhz: 15
  min_elev_deg: 10
  n_cno_thrs: 0
  cno_thrs_dbhz: 0
  fix_mode: auto
  pdop_mask_x10: 250
  tdop_mask_x10: 250
  p_acc_mask_m: 100
  t_acc_mask_m: 350
constellations:
  gps: true
  galileo: true
  beidou: true
  glonass: true
  qzss: true
  sbas: true
rtk:
  mode: base
  base:
    type: fixed_lla
    latitude_deg: 52.0
    longitude_deg: 21.0
    height_m: 100.0
    position_accuracy_m: 0.01
    corrections: full
  ntrip:
    host: h
    port: 2101
    mountpoint: M
    username: u
    password: p
    gga_interval_s: 10
)");
    Config cfg;
    EXPECT_TRUE(cfg.loadFromYaml(src.path()).empty());

    TmpFile saved("");
    cfg.saveToYaml(saved.path());
    Config reloaded;
    EXPECT_TRUE(reloaded.loadFromYaml(saved.path()).empty());
}

TEST(ConfigUnknownKeys, RoverMayKeepTheBaseSection)
{
    TmpFile base(R"(
rtk:
  mode: rover
  base:
    type: fixed_ecef
    x_m: 1.0
    y_m: 2.0
    z_m: 3.0
    min_observation_time_s: 60
    required_accuracy_m: 2.0
)");
    Config cfg;
    EXPECT_TRUE(cfg.loadFromYaml(base.path()).empty());

    TmpFile scalarBase("rtk:\n  mode: rover\n  base: 5\n");
    std::vector<std::string> unknownKeys;
    EXPECT_NO_THROW(unknownKeys = cfg.loadFromYaml(scalarBase.path()));
    EXPECT_TRUE(unknownKeys.empty());
}

// --- Topics struct ---

TEST(Topics, DefaultEmpty)
{
    Topics t;
    EXPECT_EQ(t.nodeName,      "jp_gnss_hat");
    EXPECT_EQ(t.navigation,    "/gnss/navigation");
    EXPECT_EQ(t.satellites,    "/gnss/satellites");
    EXPECT_EQ(t.rfSpectrum,    "/gnss/rf_spectrum");
    EXPECT_EQ(t.navSatFix,     "/gps/fix");
    EXPECT_EQ(t.velocity,      "/gps/vel");
    EXPECT_EQ(t.timeReference, "/gps/time_reference");
    EXPECT_EQ(t.geofencingCfg, "/gnss/geofencing_cfg");
    EXPECT_EQ(t.getConfig,     "/gnss/get_config");
    EXPECT_EQ(t.setConfig,     "/gnss/set_config");
    EXPECT_EQ(t.setNodeId,     "/gnss/set_node_id");
    EXPECT_EQ(t.diagnostics,   "/diagnostics");
    EXPECT_EQ(t.rtkCorrections, "/gnss/rtk/corrections");
}

TEST(Topics, WithNodeId)
{
    Topics t("rover");
    EXPECT_EQ(t.nodeName,      "jp_gnss_hat_rover");
    EXPECT_EQ(t.navigation,    "/gnss/rover/navigation");
    EXPECT_EQ(t.satellites,    "/gnss/rover/satellites");
    EXPECT_EQ(t.rfSpectrum,    "/gnss/rover/rf_spectrum");
    EXPECT_EQ(t.geofencingCfg, "/gnss/rover/geofencing_cfg");
    EXPECT_EQ(t.getConfig,     "/gnss/rover/get_config");
    EXPECT_EQ(t.setConfig,     "/gnss/rover/set_config");
    EXPECT_EQ(t.setNodeId,     "/gnss/rover/set_node_id");
    EXPECT_EQ(t.diagnostics,   "/diagnostics");
    // Standard ROS topics unchanged regardless of node_id
    EXPECT_EQ(t.navSatFix,     "/gps/fix");
    EXPECT_EQ(t.velocity,      "/gps/vel");
    EXPECT_EQ(t.timeReference, "/gps/time_reference");
    // Shared RTK topics unchanged
    EXPECT_EQ(t.rtkCorrections, "/gnss/rtk/corrections");
}

TEST(Topics, BaseNodeId)
{
    Topics t("base");
    EXPECT_EQ(t.nodeName,   "jp_gnss_hat_base");
    EXPECT_EQ(t.navigation, "/gnss/base/navigation");
    EXPECT_EQ(t.navSatFix,  "/gps/fix");
}

}  // JimmyPaputto::test
