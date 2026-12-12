/*
 * Jimmy Paputto 2026
 */

#include "Config.hpp"
#include "Rtk.hpp"
#include "YamlUtils.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <filesystem>
#include <optional>
#include <stdexcept>

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <yaml-cpp/yaml.h>


namespace JimmyPaputto
{

namespace
{

constexpr size_t kMaxGeofences = 4;

using GnssConfigMsg = jp_gnss_hat_msgs::msg::GnssConfig;
using GeofencingResponse = jp_gnss_hat_msgs::srv::GetGeofencingCfg::Response;
using FixMode = GnssConfig::NavigationFilters::FixMode;

// The message constants are copies of the gnsshat enums: the values go
// through unchanged with a static_cast.
static_assert(GnssConfigMsg::DYNAMIC_MODEL_PORTABLE ==
    static_cast<uint8_t>(EDynamicModel::Portable));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_STATIONARY ==
    static_cast<uint8_t>(EDynamicModel::Stationary));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_PEDESTRIAN ==
    static_cast<uint8_t>(EDynamicModel::Pedestrian));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_AUTOMOTIVE ==
    static_cast<uint8_t>(EDynamicModel::Automotive));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_SEA ==
    static_cast<uint8_t>(EDynamicModel::Sea));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_AIRBORNE_1G ==
    static_cast<uint8_t>(EDynamicModel::Airborne1G));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_AIRBORNE_2G ==
    static_cast<uint8_t>(EDynamicModel::Airborne2G));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_AIRBORNE_4G ==
    static_cast<uint8_t>(EDynamicModel::Airborne4G));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_WRIST ==
    static_cast<uint8_t>(EDynamicModel::Wrist));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_BIKE ==
    static_cast<uint8_t>(EDynamicModel::Bike));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_MOWER ==
    static_cast<uint8_t>(EDynamicModel::Mower));
static_assert(GnssConfigMsg::DYNAMIC_MODEL_ESCOOTER ==
    static_cast<uint8_t>(EDynamicModel::Escooter));

static_assert(GnssConfigMsg::TIMEPULSE_POLARITY_FALLING_EDGE ==
    static_cast<uint8_t>(ETimepulsePinPolarity::FallingEdgeAtTopOfSecond));
static_assert(GnssConfigMsg::TIMEPULSE_POLARITY_RISING_EDGE ==
    static_cast<uint8_t>(ETimepulsePinPolarity::RisingEdgeAtTopOfSecond));

static_assert(GnssConfigMsg::GEOFENCING_PIO_PIN_POLARITY_LOW_MEANS_INSIDE ==
    static_cast<uint8_t>(EPioPinPolarity::LowMeansInside));
static_assert(GnssConfigMsg::GEOFENCING_PIO_PIN_POLARITY_LOW_MEANS_OUTSIDE ==
    static_cast<uint8_t>(EPioPinPolarity::LowMeansOutside));
static_assert(GeofencingResponse::PIN_POLARITY_LOW_MEANS_INSIDE ==
    static_cast<uint8_t>(EPioPinPolarity::LowMeansInside));
static_assert(GeofencingResponse::PIN_POLARITY_LOW_MEANS_OUTSIDE ==
    static_cast<uint8_t>(EPioPinPolarity::LowMeansOutside));

static_assert(GeofencingResponse::CONFIDENCE_LEVEL_NONE ==
    GnssConfigMsg::GEOFENCING_CONFIDENCE_LEVEL_NONE);
static_assert(GeofencingResponse::CONFIDENCE_LEVEL_68 ==
    GnssConfigMsg::GEOFENCING_CONFIDENCE_LEVEL_68);
static_assert(GeofencingResponse::CONFIDENCE_LEVEL_95 ==
    GnssConfigMsg::GEOFENCING_CONFIDENCE_LEVEL_95);
static_assert(GeofencingResponse::CONFIDENCE_LEVEL_99_7 ==
    GnssConfigMsg::GEOFENCING_CONFIDENCE_LEVEL_99_7);
static_assert(GeofencingResponse::CONFIDENCE_LEVEL_99_99 ==
    GnssConfigMsg::GEOFENCING_CONFIDENCE_LEVEL_99_99);
static_assert(GeofencingResponse::CONFIDENCE_LEVEL_99_9999 ==
    GnssConfigMsg::GEOFENCING_CONFIDENCE_LEVEL_99_9999);

static_assert(jp_gnss_hat_msgs::msg::NavigationFilters::FIX_MODE_2D ==
    static_cast<uint8_t>(FixMode::Only2D));
static_assert(jp_gnss_hat_msgs::msg::NavigationFilters::FIX_MODE_3D ==
    static_cast<uint8_t>(FixMode::Only3D));
static_assert(jp_gnss_hat_msgs::msg::NavigationFilters::FIX_MODE_AUTO ==
    static_cast<uint8_t>(FixMode::Auto));

struct DynamicModelName
{
    EDynamicModel model;
    const char* name;
};

constexpr std::array<DynamicModelName, 12> kDynamicModels{{
    {EDynamicModel::Portable,   "portable"},
    {EDynamicModel::Stationary, "stationary"},
    {EDynamicModel::Pedestrian, "pedestrian"},
    {EDynamicModel::Automotive, "automotive"},
    {EDynamicModel::Sea,        "sea"},
    {EDynamicModel::Airborne1G, "airborne_1g"},
    {EDynamicModel::Airborne2G, "airborne_2g"},
    {EDynamicModel::Airborne4G, "airborne_4g"},
    {EDynamicModel::Wrist,      "wrist"},
    {EDynamicModel::Bike,       "bike"},
    {EDynamicModel::Mower,      "mower"},
    {EDynamicModel::Escooter,   "escooter"},
}};

std::optional<EDynamicModel> dynamicModelFromName(const std::string& name)
{
    for (const auto& entry : kDynamicModels)
    {
        if (name == entry.name)
            return entry.model;
    }
    return std::nullopt;
}

std::optional<EDynamicModel> dynamicModelFromValue(const uint8_t value)
{
    for (const auto& entry : kDynamicModels)
    {
        if (value == static_cast<uint8_t>(entry.model))
            return entry.model;
    }
    return std::nullopt;
}

std::string dynamicModelNames()
{
    std::string names;
    for (const auto& entry : kDynamicModels)
    {
        if (!names.empty())
            names += ", ";
        names += entry.name;
    }
    return names;
}

[[noreturn]] void throwErrno(const std::string& what, const int err)
{
    throw std::runtime_error(what + ": " + std::strerror(err));
}

// Replaces the file atomically: a crash or a failed write leaves the old file
// intact instead of a truncated one. A symlink is followed, so the file it
// points to is replaced. An existing file keeps its owner and mode, which
// matters because the node usually runs as root.
void writeFileAtomically(const std::string& path, const std::string& content)
{
    const std::filesystem::path target = std::filesystem::weakly_canonical(path);
    const std::string tmp = target.string() + ".tmp";

    struct stat old{};
    const bool exists = ::stat(target.c_str(), &old) == 0;

    const int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC | O_CLOEXEC,
        0644);
    if (fd < 0)
        throwErrno("Cannot open " + tmp + " for writing", errno);

    const auto fail = [&](const std::string& what)
    {
        const int err = errno;
        ::close(fd);
        ::unlink(tmp.c_str());
        throwErrno(what, err);
    };

    for (size_t written = 0; written < content.size();)
    {
        const ssize_t n = ::write(fd, content.data() + written,
            content.size() - written);
        if (n < 0 && errno == EINTR)
            continue;
        if (n < 0)
            fail("Cannot write " + tmp);
        written += static_cast<size_t>(n);
    }

    if (exists)
    {
        // Only root may give the file away; anyone else keeps owning it.
        if (::fchown(fd, old.st_uid, old.st_gid) != 0 && errno != EPERM)
            fail("Cannot set the owner of " + tmp);
        if (::fchmod(fd, old.st_mode & 07777) != 0)
            fail("Cannot set the mode of " + tmp);
    }
    if (::fsync(fd) != 0)
        fail("Cannot sync " + tmp);

    if (::close(fd) != 0)
    {
        const int err = errno;
        ::unlink(tmp.c_str());
        throwErrno("Cannot close " + tmp, err);
    }
    if (::rename(tmp.c_str(), target.c_str()) != 0)
    {
        const int err = errno;
        ::unlink(tmp.c_str());
        throwErrno("Cannot replace " + target.string(), err);
    }
}

TimepulsePinConfig::Pulse loadPulse(
    const YAML::Node& parent, const std::string& key, const std::string& path)
{
    TimepulsePinConfig::Pulse pulse{.frequency = 1, .pulseWidth = 0.1f};
    const auto node = yaml::optionalMap(parent, key, path);
    if (!node)
        return pulse;

    pulse.frequency = yaml::value<uint32_t>(
        *node, "frequency", path + ".frequency", pulse.frequency);
    pulse.pulseWidth = yaml::value<float>(
        *node, "pulse_width", path + ".pulse_width", pulse.pulseWidth);
    return pulse;
}

// A missing section disables the timepulse; a present one is active unless
// it says otherwise.
TimepulsePinConfig loadTimepulse(const YAML::Node& root)
{
    TimepulsePinConfig tp{};
    tp.fixedPulse = {.frequency = 1, .pulseWidth = 0.1f};
    tp.polarity = ETimepulsePinPolarity::RisingEdgeAtTopOfSecond;

    const auto node = yaml::optionalMap(root, "timepulse", "timepulse");
    if (!node)
    {
        tp.active = false;
        return tp;
    }

    tp.active = yaml::value<bool>(*node, "active", "timepulse.active", true);
    tp.fixedPulse =
        loadPulse(*node, "fixed_pulse", "timepulse.fixed_pulse");
    if (yaml::optionalMap(*node, "pulse_when_no_fix",
            "timepulse.pulse_when_no_fix"))
    {
        tp.pulseWhenNoFix = loadPulse(
            *node, "pulse_when_no_fix", "timepulse.pulse_when_no_fix");
    }

    const auto polarity = yaml::value<std::string>(
        *node, "polarity", "timepulse.polarity", "rising");
    if (polarity == "rising")
        tp.polarity = ETimepulsePinPolarity::RisingEdgeAtTopOfSecond;
    else if (polarity == "falling")
        tp.polarity = ETimepulsePinPolarity::FallingEdgeAtTopOfSecond;
    else
        yaml::fail("timepulse.polarity",
            "expected \"rising\" or \"falling\", got \"" + polarity + "\"");

    return tp;
}

std::optional<GnssConfig::Geofencing> loadGeofencing(const YAML::Node& root)
{
    const auto node = yaml::optionalMap(root, "geofencing", "geofencing");
    if (!node)
        return std::nullopt;

    GnssConfig::Geofencing geo{};
    geo.confidenceLevel = yaml::value<uint8_t>(
        *node, "confidence_level", "geofencing.confidence_level", 0);

    const auto polarity = yaml::optionalValue<std::string>(
        *node, "pio_pin_polarity", "geofencing.pio_pin_polarity");
    if (polarity)
    {
        if (*polarity == "low_means_inside")
            geo.pioPinPolarity = EPioPinPolarity::LowMeansInside;
        else if (*polarity == "low_means_outside")
            geo.pioPinPolarity = EPioPinPolarity::LowMeansOutside;
        else
            yaml::fail("geofencing.pio_pin_polarity",
                "expected \"low_means_inside\" or \"low_means_outside\", "
                "got \"" + *polarity + "\"");
    }

    const YAML::Node fences = (*node)["geofences"];
    if (!fences.IsDefined())
        return geo;
    if (!fences.IsSequence())
        yaml::fail("geofencing.geofences", "expected a list");
    if (fences.size() > kMaxGeofences)
    {
        yaml::fail("geofencing.geofences",
            "at most " + std::to_string(kMaxGeofences) + " geofences are "
            "supported, got " + std::to_string(fences.size()));
    }

    for (size_t i = 0; i < fences.size(); ++i)
    {
        const std::string path =
            "geofencing.geofences[" + std::to_string(i) + "]";
        if (!fences[i].IsMap())
            yaml::fail(path, "expected a mapping with lat, lon and radius");

        Geofence gf;
        gf.lat    = yaml::requiredValue<float>(fences[i], "lat", path + ".lat");
        gf.lon    = yaml::requiredValue<float>(fences[i], "lon", path + ".lon");
        gf.radius = yaml::requiredValue<float>(
            fences[i], "radius", path + ".radius");
        geo.geofences.push_back(gf);
    }

    return geo;
}

std::string fixModeName(const FixMode mode)
{
    switch (mode)
    {
        case FixMode::Only2D: return "2d";
        case FixMode::Only3D: return "3d";
        default:              return "auto";
    }
}

// Ranges are checked by gnsshat in start(); here only the YAML types are.
std::optional<GnssConfig::NavigationFilters> loadNavigationFilters(
    const YAML::Node& root)
{
    const auto node =
        yaml::optionalMap(root, "navigation_filters", "navigation_filters");
    if (!node)
        return std::nullopt;

    const auto get = [&node]<typename T>(std::optional<T>& field,
        const std::string& key)
    {
        field = yaml::optionalValue<T>(*node, key, "navigation_filters." + key);
    };

    GnssConfig::NavigationFilters f{};
    get(f.minSvs, "min_svs");
    get(f.maxSvs, "max_svs");
    get(f.minCno_dBHz, "min_cno_dbhz");
    get(f.minElev_deg, "min_elev_deg");
    get(f.nCnoThrs, "n_cno_thrs");
    get(f.cnoThrs_dBHz, "cno_thrs_dbhz");
    get(f.pdopMask_x10, "pdop_mask_x10");
    get(f.tdopMask_x10, "tdop_mask_x10");
    get(f.pAccMask_m, "p_acc_mask_m");
    get(f.tAccMask_m, "t_acc_mask_m");

    const auto fixMode = yaml::optionalValue<std::string>(
        *node, "fix_mode", "navigation_filters.fix_mode");
    if (fixMode)
    {
        if (*fixMode == "2d")
            f.fixMode = FixMode::Only2D;
        else if (*fixMode == "3d")
            f.fixMode = FixMode::Only3D;
        else if (*fixMode == "auto")
            f.fixMode = FixMode::Auto;
        else
            yaml::fail("navigation_filters.fix_mode",
                "expected \"2d\", \"3d\" or \"auto\", got \"" + *fixMode + "\"");
    }

    return f;
}

void saveNavigationFilters(
    YAML::Emitter& out, const GnssConfig::NavigationFilters& f)
{
    // Cast to int: yaml-cpp emits (u)int8_t as a character.
    const auto put = [&out](const char* key, const auto& field)
    {
        if (field)
            out << YAML::Key << key << YAML::Value << static_cast<int>(*field);
    };

    out << YAML::Key << "navigation_filters" << YAML::Value << YAML::BeginMap;
    put("min_svs", f.minSvs);
    put("max_svs", f.maxSvs);
    put("min_cno_dbhz", f.minCno_dBHz);
    put("min_elev_deg", f.minElev_deg);
    put("n_cno_thrs", f.nCnoThrs);
    put("cno_thrs_dbhz", f.cnoThrs_dBHz);
    if (f.fixMode)
        out << YAML::Key << "fix_mode" << YAML::Value << fixModeName(*f.fixMode);
    put("pdop_mask_x10", f.pdopMask_x10);
    put("tdop_mask_x10", f.tdopMask_x10);
    put("p_acc_mask_m", f.pAccMask_m);
    put("t_acc_mask_m", f.tAccMask_m);
    out << YAML::EndMap;
}

template <typename T, typename M>
void toMsgField(const std::optional<T>& field, bool& has, M& value)
{
    has = field.has_value();
    if (field)
        value = static_cast<M>(*field);
}

template <typename T, typename M>
void fromMsgField(std::optional<T>& field, const bool has, const M& value)
{
    if (has)
        field = static_cast<T>(value);
}

jp_gnss_hat_msgs::msg::NavigationFilters navigationFiltersToMsg(
    const GnssConfig::NavigationFilters& f)
{
    jp_gnss_hat_msgs::msg::NavigationFilters m;
    toMsgField(f.minSvs, m.has_min_svs, m.min_svs);
    toMsgField(f.maxSvs, m.has_max_svs, m.max_svs);
    toMsgField(f.minCno_dBHz, m.has_min_cno_dbhz, m.min_cno_dbhz);
    toMsgField(f.minElev_deg, m.has_min_elev_deg, m.min_elev_deg);
    toMsgField(f.nCnoThrs, m.has_n_cno_thrs, m.n_cno_thrs);
    toMsgField(f.cnoThrs_dBHz, m.has_cno_thrs_dbhz, m.cno_thrs_dbhz);
    toMsgField(f.fixMode, m.has_fix_mode, m.fix_mode);
    toMsgField(f.pdopMask_x10, m.has_pdop_mask_x10, m.pdop_mask_x10);
    toMsgField(f.tdopMask_x10, m.has_tdop_mask_x10, m.tdop_mask_x10);
    toMsgField(f.pAccMask_m, m.has_p_acc_mask_m, m.p_acc_mask_m);
    toMsgField(f.tAccMask_m, m.has_t_acc_mask_m, m.t_acc_mask_m);
    return m;
}

// No has_* flag set means no filters, so clients unaware of this field keep
// the receiver defaults.
std::optional<GnssConfig::NavigationFilters> navigationFiltersFromMsg(
    const jp_gnss_hat_msgs::msg::NavigationFilters& m)
{
    GnssConfig::NavigationFilters f{};
    fromMsgField(f.minSvs, m.has_min_svs, m.min_svs);
    fromMsgField(f.maxSvs, m.has_max_svs, m.max_svs);
    fromMsgField(f.minCno_dBHz, m.has_min_cno_dbhz, m.min_cno_dbhz);
    fromMsgField(f.minElev_deg, m.has_min_elev_deg, m.min_elev_deg);
    fromMsgField(f.nCnoThrs, m.has_n_cno_thrs, m.n_cno_thrs);
    fromMsgField(f.cnoThrs_dBHz, m.has_cno_thrs_dbhz, m.cno_thrs_dbhz);
    fromMsgField(f.fixMode, m.has_fix_mode, m.fix_mode);
    fromMsgField(f.pdopMask_x10, m.has_pdop_mask_x10, m.pdop_mask_x10);
    fromMsgField(f.tdopMask_x10, m.has_tdop_mask_x10, m.tdop_mask_x10);
    fromMsgField(f.pAccMask_m, m.has_p_acc_mask_m, m.p_acc_mask_m);
    fromMsgField(f.tAccMask_m, m.has_t_acc_mask_m, m.t_acc_mask_m);

    const bool any = f.minSvs || f.maxSvs || f.minCno_dBHz || f.minElev_deg
        || f.nCnoThrs || f.cnoThrs_dBHz || f.fixMode || f.pdopMask_x10
        || f.tdopMask_x10 || f.pAccMask_m || f.tAccMask_m;
    if (!any)
        return std::nullopt;
    return f;
}

// No section: all the systems of the HAT. A key left out stays on, as in
// GnssConfig::Constellations; which choices the HAT accepts is checked by
// gnsshat in start().
std::optional<GnssConfig::Constellations> loadConstellations(
    const YAML::Node& root)
{
    const auto node =
        yaml::optionalMap(root, "constellations", "constellations");
    if (!node)
        return std::nullopt;

    const auto get = [&node](bool& field, const std::string& key)
    {
        field = yaml::value<bool>(*node, key, "constellations." + key, field);
    };

    GnssConfig::Constellations c{};
    get(c.gps, "gps");
    get(c.galileo, "galileo");
    get(c.beidou, "beidou");
    get(c.glonass, "glonass");
    get(c.qzss, "qzss");
    get(c.sbas, "sbas");
    return c;
}

void saveConstellations(
    YAML::Emitter& out, const GnssConfig::Constellations& c)
{
    out << YAML::Key << "constellations" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "gps" << YAML::Value << c.gps;
    out << YAML::Key << "galileo" << YAML::Value << c.galileo;
    out << YAML::Key << "beidou" << YAML::Value << c.beidou;
    out << YAML::Key << "glonass" << YAML::Value << c.glonass;
    out << YAML::Key << "qzss" << YAML::Value << c.qzss;
    out << YAML::Key << "sbas" << YAML::Value << c.sbas;
    out << YAML::EndMap;
}

bool isMap(const YAML::Node& node)
{
    return node.IsDefined() && node.IsMap();
}

void addUnknownKeys(const YAML::Node& node, const std::string& path,
    const std::vector<std::string>& knownKeys,
    std::vector<std::string>& unknownKeys)
{
    if (!isMap(node))
        return;

    for (const auto& entry : node)
    {
        const auto& key = entry.first.Scalar();
        if (std::ranges::find(knownKeys, key) == knownKeys.end())
            unknownKeys.push_back(yaml::joinKey(path, key));
    }
}

// The loaders look up the keys they know and never see any other: an optional
// key with a typo silently takes its default.
std::vector<std::string> findUnknownKeys(const YAML::Node& root)
{
    const std::vector<std::string> pulseKeys{"frequency", "pulse_width"};

    std::vector<std::string> unknownKeys;
    addUnknownKeys(root, "", {"node_id", "measurement_rate_hz",
        "publish_standard_topics", "frame_id", "save_to_flash",
        "dynamic_model", "timepulse", "geofencing", "navigation_filters",
        "constellations", "rtk"}, unknownKeys);

    const YAML::Node timepulse = root["timepulse"];
    addUnknownKeys(timepulse, "timepulse",
        {"active", "fixed_pulse", "pulse_when_no_fix", "polarity"},
        unknownKeys);
    if (isMap(timepulse))
    {
        addUnknownKeys(timepulse["fixed_pulse"], "timepulse.fixed_pulse",
            pulseKeys, unknownKeys);
        addUnknownKeys(timepulse["pulse_when_no_fix"],
            "timepulse.pulse_when_no_fix", pulseKeys, unknownKeys);
    }

    const YAML::Node geofencing = root["geofencing"];
    addUnknownKeys(geofencing, "geofencing",
        {"confidence_level", "pio_pin_polarity", "geofences"}, unknownKeys);
    if (isMap(geofencing))
    {
        const YAML::Node fences = geofencing["geofences"];
        if (fences.IsDefined() && fences.IsSequence())
        {
            for (size_t i = 0; i < fences.size(); ++i)
            {
                addUnknownKeys(fences[i],
                    "geofencing.geofences[" + std::to_string(i) + "]",
                    {"lat", "lon", "radius"}, unknownKeys);
            }
        }
    }

    addUnknownKeys(root["navigation_filters"], "navigation_filters",
        {"min_svs", "max_svs", "min_cno_dbhz", "min_elev_deg", "n_cno_thrs",
            "cno_thrs_dbhz", "fix_mode", "pdop_mask_x10", "tdop_mask_x10",
            "p_acc_mask_m", "t_acc_mask_m"}, unknownKeys);

    addUnknownKeys(root["constellations"], "constellations",
        {"gps", "galileo", "beidou", "glonass", "qzss", "sbas"}, unknownKeys);

    const YAML::Node rtk = root["rtk"];
    addUnknownKeys(rtk, "rtk", {"mode", "base", "ntrip"}, unknownKeys);
    if (isMap(rtk))
    {
        addUnknownKeys(rtk["base"], "rtk.base", {"type",
            "min_observation_time_s", "required_accuracy_m", "x_m", "y_m",
            "z_m", "latitude_deg", "longitude_deg", "height_m",
            "position_accuracy_m", "corrections"}, unknownKeys);
        addUnknownKeys(rtk["ntrip"], "rtk.ntrip", {"host", "port",
            "mountpoint", "username", "password", "gga_interval_s"},
            unknownKeys);
    }

    return unknownKeys;
}

}  // namespace

std::vector<std::string> Config::loadFromYaml(const std::string& path)
{
    const YAML::Node root = YAML::LoadFile(path);
    if (!root.IsMap())
    {
        throw std::runtime_error(
            "Invalid config file " + path + ": expected a YAML mapping");
    }

    const auto nodeId =
        yaml::value<std::string>(root, "node_id", "node_id", "");
    if (!isValidNodeId(nodeId))
        throw std::runtime_error("Invalid node_id \"" + nodeId + "\" in " + path
            + ": use a letter followed by letters, digits and underscores");
    const auto publishStandardTopics = yaml::value<bool>(
        root, "publish_standard_topics", "publish_standard_topics", true);
    const auto frameId = yaml::value<std::string>(
        root, "frame_id", "frame_id", kDefaultFrameId);
    // tf2 rejects empty names, names with a leading '/' and names with spaces
    // (e.g. the HAT name "L1/L5 GNSS RTK HAT" is not a usable frame).
    if (frameId.empty() || frameId.front() == '/'
        || frameId.find_first_of(" \t") != std::string::npos)
    {
        throw std::runtime_error("Invalid frame_id \"" + frameId +
            "\": a TF frame name, non-empty, without spaces or a leading '/'");
    }

    GnssConfig config{};

    config.measurementRate_Hz = yaml::value<uint16_t>(
        root, "measurement_rate_hz", "measurement_rate_hz", 1);
    config.saveToFlash =
        yaml::value<bool>(root, "save_to_flash", "save_to_flash", false);

    const auto modelName = yaml::value<std::string>(
        root, "dynamic_model", "dynamic_model", "portable");
    const auto dynamicModel = dynamicModelFromName(modelName);
    if (!dynamicModel)
    {
        yaml::fail("dynamic_model", "expected one of " + dynamicModelNames()
            + ", got \"" + modelName + "\"");
    }
    config.dynamicModel = *dynamicModel;

    config.timepulsePinConfig = loadTimepulse(root);
    config.geofencing = loadGeofencing(root);
    config.navigationFilters = loadNavigationFilters(root);
    config.constellations = loadConstellations(root);

    std::optional<NtripConfig> ntrip;
    if (const auto rtkNode = yaml::optionalMap(root, "rtk", "rtk"))
    {
        config.rtk = RtkBridge::fromYaml(*rtkNode);
        ntrip = NtripConfig::fromYaml(*rtkNode);
    }

    nodeId_ = nodeId;
    frameId_ = frameId;
    publishStandardTopics_ = publishStandardTopics;
    ntrip_ = ntrip;
    gnssConfig_ = config;

    return findUnknownKeys(root);
}

void Config::saveToYaml(const std::string& path) const
{
    YAML::Emitter out;
    out << YAML::BeginMap;

    if (!nodeId_.empty())
        out << YAML::Key << "node_id" << YAML::Value << nodeId_;

    out << YAML::Key << "measurement_rate_hz"
        << YAML::Value << gnssConfig_.measurementRate_Hz;
    out << YAML::Key << "publish_standard_topics"
        << YAML::Value << publishStandardTopics_;
    out << YAML::Key << "frame_id" << YAML::Value << frameId_;
    out << YAML::Key << "save_to_flash"
        << YAML::Value << gnssConfig_.saveToFlash;
    out << YAML::Key << "dynamic_model"
        << YAML::Value << dynamicModelName(gnssConfig_.dynamicModel);

    out << YAML::Key << "timepulse" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "active"
        << YAML::Value << gnssConfig_.timepulsePinConfig.active;
    out << YAML::Key << "fixed_pulse" << YAML::Value << YAML::BeginMap;
    out << YAML::Key << "frequency"
        << YAML::Value << gnssConfig_.timepulsePinConfig.fixedPulse.frequency;
    out << YAML::Key << "pulse_width"
        << YAML::Value << gnssConfig_.timepulsePinConfig.fixedPulse.pulseWidth;
    out << YAML::EndMap;
    if (gnssConfig_.timepulsePinConfig.pulseWhenNoFix)
    {
        out << YAML::Key << "pulse_when_no_fix" << YAML::Value
            << YAML::BeginMap;
        out << YAML::Key << "frequency"
            << YAML::Value
            << gnssConfig_.timepulsePinConfig.pulseWhenNoFix->frequency;
        out << YAML::Key << "pulse_width"
            << YAML::Value
            << gnssConfig_.timepulsePinConfig.pulseWhenNoFix->pulseWidth;
        out << YAML::EndMap;
    }
    out << YAML::Key << "polarity" << YAML::Value
        << (gnssConfig_.timepulsePinConfig.polarity ==
                ETimepulsePinPolarity::FallingEdgeAtTopOfSecond
            ? "falling" : "rising");
    out << YAML::EndMap;

    if (gnssConfig_.geofencing)
    {
        out << YAML::Key << "geofencing" << YAML::Value << YAML::BeginMap;
        out << YAML::Key << "confidence_level"
            << YAML::Value
            << static_cast<int>(gnssConfig_.geofencing->confidenceLevel);
        if (gnssConfig_.geofencing->pioPinPolarity)
        {
            out << YAML::Key << "pio_pin_polarity" << YAML::Value
                << (*gnssConfig_.geofencing->pioPinPolarity ==
                        EPioPinPolarity::LowMeansOutside
                    ? "low_means_outside" : "low_means_inside");
        }
        out << YAML::Key << "geofences" << YAML::Value << YAML::BeginSeq;
        for (const auto& gf : gnssConfig_.geofencing->geofences)
        {
            out << YAML::BeginMap;
            out << YAML::Key << "lat" << YAML::Value << gf.lat;
            out << YAML::Key << "lon" << YAML::Value << gf.lon;
            out << YAML::Key << "radius" << YAML::Value << gf.radius;
            out << YAML::EndMap;
        }
        out << YAML::EndSeq;
        out << YAML::EndMap;
    }

    if (gnssConfig_.navigationFilters)
        saveNavigationFilters(out, *gnssConfig_.navigationFilters);

    if (gnssConfig_.constellations)
        saveConstellations(out, *gnssConfig_.constellations);

    if (gnssConfig_.rtk)
        RtkBridge::toYaml(out, *gnssConfig_.rtk, ntrip_);

    out << YAML::EndMap;

    writeFileAtomically(path, std::string(out.c_str()) + "\n");
}

jp_gnss_hat_msgs::msg::GnssConfig Config::toMsg() const
{
    jp_gnss_hat_msgs::msg::GnssConfig msg;
    msg.measurement_rate_hz = gnssConfig_.measurementRate_Hz;
    msg.dynamic_model = static_cast<uint8_t>(gnssConfig_.dynamicModel);
    msg.publish_standard_topics = publishStandardTopics_;
    msg.save_to_flash = gnssConfig_.saveToFlash;

    const auto& tp = gnssConfig_.timepulsePinConfig;
    msg.timepulse_active = tp.active;
    msg.timepulse_frequency = tp.fixedPulse.frequency;
    msg.timepulse_pulse_width = tp.fixedPulse.pulseWidth;
    msg.timepulse_has_no_fix_pulse = tp.pulseWhenNoFix.has_value();
    if (tp.pulseWhenNoFix)
    {
        msg.timepulse_no_fix_frequency = tp.pulseWhenNoFix->frequency;
        msg.timepulse_no_fix_pulse_width = tp.pulseWhenNoFix->pulseWidth;
    }
    msg.timepulse_polarity = static_cast<uint8_t>(tp.polarity);

    msg.geofencing_enabled = gnssConfig_.geofencing.has_value();
    if (gnssConfig_.geofencing)
    {
        msg.geofencing_confidence_level =
            gnssConfig_.geofencing->confidenceLevel;
        msg.geofencing_has_pio_pin_polarity =
            gnssConfig_.geofencing->pioPinPolarity.has_value();
        if (gnssConfig_.geofencing->pioPinPolarity)
            msg.geofencing_pio_pin_polarity =
                static_cast<uint8_t>(*gnssConfig_.geofencing->pioPinPolarity);
        for (const auto& gf : gnssConfig_.geofencing->geofences)
        {
            jp_gnss_hat_msgs::msg::Geofence fence;
            fence.lat = gf.lat;
            fence.lon = gf.lon;
            fence.radius = gf.radius;
            msg.geofences.push_back(fence);
        }
    }

    msg.rtk_enabled = gnssConfig_.rtk.has_value();
    if (gnssConfig_.rtk)
        RtkBridge::toMsg(*gnssConfig_.rtk, msg);

    if (gnssConfig_.navigationFilters)
        msg.navigation_filters =
            navigationFiltersToMsg(*gnssConfig_.navigationFilters);

    msg.has_constellations = gnssConfig_.constellations.has_value();
    if (gnssConfig_.constellations)
    {
        const auto& c = *gnssConfig_.constellations;
        msg.constellations.gps = c.gps;
        msg.constellations.galileo = c.galileo;
        msg.constellations.beidou = c.beidou;
        msg.constellations.glonass = c.glonass;
        msg.constellations.qzss = c.qzss;
        msg.constellations.sbas = c.sbas;
    }

    return msg;
}

void Config::fromMsg(const jp_gnss_hat_msgs::msg::GnssConfig& msg)
{
    GnssConfig config{};
    config.measurementRate_Hz = msg.measurement_rate_hz;
    const auto dynamicModel = dynamicModelFromValue(msg.dynamic_model);
    if (!dynamicModel)
    {
        throw std::runtime_error("Invalid dynamic_model: " +
            std::to_string(msg.dynamic_model));
    }
    config.dynamicModel = *dynamicModel;
    config.saveToFlash = msg.save_to_flash;

    config.timepulsePinConfig.active = msg.timepulse_active;
    config.timepulsePinConfig.fixedPulse.frequency = msg.timepulse_frequency;
    config.timepulsePinConfig.fixedPulse.pulseWidth = msg.timepulse_pulse_width;
    if (msg.timepulse_has_no_fix_pulse)
    {
        TimepulsePinConfig::Pulse noFix;
        noFix.frequency = msg.timepulse_no_fix_frequency;
        noFix.pulseWidth = msg.timepulse_no_fix_pulse_width;
        config.timepulsePinConfig.pulseWhenNoFix = noFix;
    }
    if (msg.timepulse_polarity > static_cast<uint8_t>(
            ETimepulsePinPolarity::RisingEdgeAtTopOfSecond))
    {
        throw std::runtime_error("Invalid timepulse_polarity: " +
            std::to_string(msg.timepulse_polarity));
    }
    config.timepulsePinConfig.polarity =
        static_cast<ETimepulsePinPolarity>(msg.timepulse_polarity);

    if (msg.geofencing_enabled)
    {
        if (msg.geofences.size() > kMaxGeofences)
        {
            throw std::runtime_error(
                "At most " + std::to_string(kMaxGeofences) +
                " geofences are supported, got " +
                std::to_string(msg.geofences.size()));
        }

        GnssConfig::Geofencing geo{};
        geo.confidenceLevel = msg.geofencing_confidence_level;
        if (msg.geofencing_has_pio_pin_polarity)
        {
            if (msg.geofencing_pio_pin_polarity > static_cast<uint8_t>(
                    EPioPinPolarity::LowMeansOutside))
            {
                throw std::runtime_error(
                    "Invalid geofencing_pio_pin_polarity: " +
                    std::to_string(msg.geofencing_pio_pin_polarity));
            }
            geo.pioPinPolarity =
                static_cast<EPioPinPolarity>(msg.geofencing_pio_pin_polarity);
        }
        for (const auto& f : msg.geofences)
        {
            Geofence gf;
            gf.lat = f.lat;
            gf.lon = f.lon;
            gf.radius = f.radius;
            geo.geofences.push_back(gf);
        }
        config.geofencing = geo;
    }

    if (msg.rtk_enabled)
        config.rtk = RtkBridge::fromMsg(msg);

    config.navigationFilters =
        navigationFiltersFromMsg(msg.navigation_filters);

    if (msg.has_constellations)
    {
        const auto& c = msg.constellations;
        config.constellations = GnssConfig::Constellations{
            .gps = c.gps,
            .galileo = c.galileo,
            .beidou = c.beidou,
            .glonass = c.glonass,
            .qzss = c.qzss,
            .sbas = c.sbas
        };
    }

    publishStandardTopics_ = msg.publish_standard_topics;
    gnssConfig_ = config;
}

jp_gnss_hat_msgs::srv::GetGeofencingCfg::Response Config::toGeofencingResponse() const
{
    jp_gnss_hat_msgs::srv::GetGeofencingCfg::Response response{};

    const auto& geo = gnssConfig_.geofencing;
    if (!geo)
    {
        response.enabled = false;
        return response;
    }

    response.enabled = true;
    response.pio_enabled = geo->pioPinPolarity.has_value();
    if (geo->pioPinPolarity)
        response.pin_polarity = static_cast<uint8_t>(*geo->pioPinPolarity);
    response.confidence_level = geo->confidenceLevel;
    for (const auto& gf : geo->geofences)
    {
        jp_gnss_hat_msgs::msg::Geofence fence;
        fence.lat = gf.lat;
        fence.lon = gf.lon;
        fence.radius = gf.radius;
        response.geofences.push_back(fence);
    }

    return response;
}

const char* Config::dynamicModelName(const EDynamicModel model)
{
    for (const auto& entry : kDynamicModels)
    {
        if (entry.model == model)
            return entry.name;
    }
    return "unknown";
}

bool Config::isValidNodeId(const std::string& nodeId)
{
    if (nodeId.empty())
        return true;
    if (!std::isalpha(static_cast<unsigned char>(nodeId.front())))
        return false;
    return std::ranges::all_of(nodeId, [](const char c) {
        return std::isalnum(static_cast<unsigned char>(c)) || c == '_';
    });
}

void Config::saveNodeId(const std::string& path, const std::string& nodeId)
{
    YAML::Node root = YAML::LoadFile(path);
    if (!root.IsMap())
    {
        throw std::runtime_error(
            "Invalid config file " + path + ": expected a YAML mapping");
    }

    if (nodeId.empty())
        root.remove("node_id");
    else
        root["node_id"] = nodeId;

    YAML::Emitter out;
    out << root;
    writeFileAtomically(path, std::string(out.c_str()) + "\n");
}

std::string Config::readNodeId(const std::string& path)
{
    try
    {
        auto yaml = YAML::LoadFile(path);
        return yaml["node_id"].as<std::string>("");
    }
    catch (...)
    {
        return "";
    }
}

}  // JimmyPaputto
