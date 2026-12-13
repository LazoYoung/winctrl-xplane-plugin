#include "ixeg733-pap3-mcp-profile.h"

#include "dataref.h"
#include "product-pap3-mcp.h"

#include <algorithm>
#include <cmath>
#include <utility>

namespace {
    constexpr const char *kPower = "ixeg/733/electrical/dcelectronic1_ishot";
    constexpr const char *kPanelLight = "ixeg/733/rheostats/light_afds_act";

    constexpr const char *kSpeed = "sim/cockpit/autopilot/airspeed";
    constexpr const char *kIsMach = "sim/cockpit/autopilot/airspeed_is_mach";
    constexpr const char *kSpeedBlank = "ixeg/733/mcp/speed_is_blank";
    constexpr const char *kHeading = "sim/cockpit/autopilot/heading_mag";
    constexpr const char *kAltitude = "sim/cockpit/autopilot/altitude";
    constexpr const char *kVerticalSpeed = "ixeg/733/MCP/mcp_vs_dial_ann";
    constexpr const char *kVerticalSpeedBlank = "ixeg/733/mcp/vs_is_blank";
    constexpr const char *kCrsCapt = "sim/cockpit/radios/nav1_obs_degm";
    constexpr const char *kCrsFo = "sim/cockpit/radios/nav2_obs_degm2";

    constexpr const char *kAltitudeKnob = "ixeg/733/MCP/mcp_alt_target_act";

    int wrapDegrees(float value) {
        return (static_cast<int>(std::lround(value)) % 360 + 360) % 360;
    }
} // namespace

IXEG733PAP3MCPProfile::IXEG733PAP3MCPProfile(ProductPAP3MCP *product) :
    PAP3MCPAircraftProfile(product) {
    product->setAllLedsEnabled(false);

    Dataref::getInstance()->monitorExistingDataref<float>(kPanelLight, [this](float) {
        updateBrightness();
    },
        this);

    Dataref::getInstance()->monitorExistingDataref<float>(kPower, [this, product](float) {
        updateBrightness();
        product->forceStateSync();
    },
        this);

    // The annunciators are brightness levels, which stay well below 1 when lit
    static constexpr std::pair<const char *, PAP3MCPLed> annunciators[] = {
        {"ixeg/733/MCP/mcp_n1_ann", PAP3MCPLed::N1},
        {"ixeg/733/MCP/mcp_speed_ann", PAP3MCPLed::SPEED},
        {"ixeg/733/MCP/mcp_vnav_ann", PAP3MCPLed::VNAV},
        {"ixeg/733/MCP/mcp_level_change_ann", PAP3MCPLed::LVL_CHG},
        {"ixeg/733/MCP/mcp_hdg_ann", PAP3MCPLed::HDG_SEL},
        {"ixeg/733/MCP/mcp_lnav_ann", PAP3MCPLed::LNAV},
        {"ixeg/733/MCP/mcp_vor_loc_ann", PAP3MCPLed::VORLOC},
        {"ixeg/733/MCP/mcp_app_ann", PAP3MCPLed::APP},
        {"ixeg/733/MCP/mcp_alt_hold_ann", PAP3MCPLed::ALT_HLD},
        {"ixeg/733/MCP/mcp_vs_ann", PAP3MCPLed::VS},
        {"ixeg/733/MCP/mcp_a_comm_ann", PAP3MCPLed::CMD_A},
        {"ixeg/733/MCP/mcp_a_cws_ann", PAP3MCPLed::CWS_A},
        {"ixeg/733/MCP/mcp_b_comm_ann", PAP3MCPLed::CMD_B},
        {"ixeg/733/MCP/mcp_b_cws_ann", PAP3MCPLed::CWS_B},
        {"ixeg/733/MCP/mcp_at_arm_ann", PAP3MCPLed::AT_ARM},
        {"ixeg/733/mcp/fd_master_pt", PAP3MCPLed::MA_CAPT},
        {"ixeg/733/mcp/fd_master_cp", PAP3MCPLed::MA_FO},
    };

    for (const auto &[dataref, led] : annunciators) {
        Dataref::getInstance()->monitorExistingDataref<float>(dataref, [product, led](float level) {
            product->setLedBrightness(led, level > 0.0f ? 1 : 0);
        },
            this);
    }

    // The monitors only report changes, so an unpowered aircraft would otherwise keep the product's defaults
    updateBrightness();
}

bool IXEG733PAP3MCPProfile::IsEligible() {
    return Dataref::getInstance()->exists(kAltitudeKnob);
}

const std::vector<std::string> &IXEG733PAP3MCPProfile::displayDatarefs() const {
    static const std::vector<std::string> datarefs = {
        kPower,
        kSpeed,
        kIsMach,
        kSpeedBlank,
        kHeading,
        kAltitude,
        kVerticalSpeed,
        kVerticalSpeedBlank,
        kCrsCapt,
        kCrsFo,
    };
    return datarefs;
}

const std::unordered_map<uint16_t, PAP3MCPButtonDef> &IXEG733PAP3MCPProfile::buttonDefs() const {
    static const std::unordered_map<uint16_t, PAP3MCPButtonDef> buttons = {};
    return buttons;
}

const std::vector<PAP3MCPEncoderDef> &IXEG733PAP3MCPProfile::encoderDefs() const {
    static const std::vector<PAP3MCPEncoderDef> encoders = {};
    return encoders;
}

void IXEG733PAP3MCPProfile::updateDisplayData(PAP3MCPDisplayData &data) {
    auto dataref = Dataref::getInstance();

    data.displayEnabled = dataref->getCached<bool>(kPower);
    data.displayTest = false;
    data.showLabels = false;
    data.showDashesWhenInactive = false;
    data.digitA = false;
    data.digitB = false;
    data.machDigits = 2;

    data.spdMach = dataref->getCached<bool>(kIsMach);
    data.speed = dataref->getCached<float>(kSpeed);
    data.speedVisible = !dataref->getCached<bool>(kSpeedBlank);
    data.heading = wrapDegrees(dataref->getCached<float>(kHeading));
    data.altitude = static_cast<int>(std::lround(dataref->getCached<float>(kAltitude)));
    data.verticalSpeed = std::round(dataref->getCached<float>(kVerticalSpeed));
    data.verticalSpeedVisible = !dataref->getCached<bool>(kVerticalSpeedBlank);
    data.crsCapt = wrapDegrees(dataref->getCached<float>(kCrsCapt));
    data.crsFo = wrapDegrees(dataref->getCached<float>(kCrsFo));
}

void IXEG733PAP3MCPProfile::buttonPressed(const PAP3MCPButtonDef *button, XPLMCommandPhase phase) {
    (void) button;
    (void) phase;
}

void IXEG733PAP3MCPProfile::encoderRotated(const PAP3MCPEncoderDef *encoder, int8_t delta) {
    // The hardware reports knob detents as buttons
    (void) encoder;
    (void) delta;
}

void IXEG733PAP3MCPProfile::updateBrightness() {
    bool powered = Dataref::getInstance()->get<bool>(kPower);
    float level = std::clamp(Dataref::getInstance()->get<float>(kPanelLight), 0.0f, 1.0f);

    product->setLedBrightness(PAP3MCPLed::BACKLIGHT, powered ? static_cast<uint8_t>(level * 255) : 0);
    product->setLedBrightness(PAP3MCPLed::LCD_BACKLIGHT, powered ? 255 : 0);
    product->setLedBrightness(PAP3MCPLed::OVERALL_LED_BRIGHTNESS, powered ? 255 : 0);
}
