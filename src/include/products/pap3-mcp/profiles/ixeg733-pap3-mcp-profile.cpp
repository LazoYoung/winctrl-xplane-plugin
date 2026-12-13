#include "ixeg733-pap3-mcp-profile.h"

#include "appstate.h"
#include "dataref.h"
#include "product-pap3-mcp.h"

#include <algorithm>
#include <cmath>
#include <utility>
#include <XPLMProcessing.h>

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

    constexpr const char *kSpeedKnob = "ixeg/733/MCP/mcp_ias_mach_act";
    constexpr const char *kHeadingKnob = "ixeg/733/MCP/mcp_heading_bug_act";
    constexpr const char *kAltitudeKnob = "ixeg/733/MCP/mcp_alt_target_act";
    constexpr const char *kVerticalSpeedKnob = "ixeg/733/MCP/mcp_vs_target_act";
    constexpr const char *kCrsCaptKnob = "ixeg/733/MCP/mcp_plt_course_act";
    constexpr const char *kCrsFoKnob = "ixeg/733/MCP/mcp_cplt_course_act";

    constexpr const char *kFlightDirectorCapt = "ixeg/733/MCP/mcp_plt_fd_act";
    constexpr const char *kFlightDirectorFo = "ixeg/733/MCP/mcp_cplt_fd_act";
    constexpr const char *kAutothrottleArm = "ixeg/733/MCP/mcp_at_arm_act";
    constexpr const char *kBankAngle = "ixeg/733/MCP/mcp_bank_angle_act";
    constexpr const char *kDisengageBar = "ixeg/733/MCP/mcp_ap_disengage_act";

    int wrapDegrees(float value) {
        return (static_cast<int>(std::lround(value)) % 360 + 360) % 360;
    }
} // namespace

float ClickCounter::next(float count) {
    int direction = pending > 0 ? 1 : -1;
    float target = count + direction;

    if (target < 0 || target > maxCount) {
        // Hop away from the edge instead of wrapping. The aircraft reads the hop as one click
        // the other way, so one more click is needed to make up for it.
        pending += direction;
        return count - 5 * direction;
    }

    pending -= direction;
    return target;
}

IXEG733PAP3MCPProfile::IXEG733PAP3MCPProfile(ProductPAP3MCP *product) :
    PAP3MCPAircraftProfile(product),
    clickCounters{{{kSpeedKnob, 399}, {kAltitudeKnob, 1999}, {kVerticalSpeedKnob, 59}}} {
    product->setAllLedsEnabled(false);

    Dataref::getInstance()->monitorExistingDataref<float>(kPanelLight, [this](float) {
        updateBrightness();
    },
        this);

    Dataref::getInstance()->monitorExistingDataref<bool>(kPower, [this, product](bool) {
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

    // Drops the magnetic A/T ARM switch when the aircraft disarms
    Dataref::getInstance()->monitorExistingDataref<float>(kAutothrottleArm, [product](float armed) {
        product->setATSolenoid(armed > 0.5f);
    },
        this);

    // Scheduled by each knob detent
    for (ClickCounter &counter : clickCounters) {
        XPLMRegisterFlightLoopCallback(writeNextClick, 0.0f, &counter);
    }

    // The monitors only report changes, so an unpowered aircraft would otherwise keep the product's defaults
    updateBrightness();
}

IXEG733PAP3MCPProfile::~IXEG733PAP3MCPProfile() {
    for (ClickCounter &counter : clickCounters) {
        XPLMUnregisterFlightLoopCallback(writeNextClick, &counter);
    }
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
    // The documented ixeg/733/autopilot commands leave the cockpit buttons pushed in, so the
    // buttons are pressed and released through their datarefs, as the mouse does
    static const std::unordered_map<uint16_t, PAP3MCPButtonDef> buttons = {
        {0, {"N1", "ixeg/733/MCP/mcp_n1_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {1, {"SPEED", "ixeg/733/MCP/mcp_speed_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {2, {"VNAV", "ixeg/733/MCP/mcp_vnav_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {3, {"LVL CHG", "ixeg/733/MCP/mcp_level_change_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {4, {"HDG SEL", "ixeg/733/MCP/mcp_hdg_select_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {5, {"LNAV", "ixeg/733/MCP/mcp_lnav_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {6, {"VOR LOC", "ixeg/733/MCP/mcp_vor_loc_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {7, {"APP", "ixeg/733/MCP/mcp_app_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {8, {"ALT HLD", "ixeg/733/MCP/mcp_alt_hold_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {9, {"V/S", "ixeg/733/MCP/mcp_vert_speed_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {10, {"CMD A", "ixeg/733/MCP/mcp_a_cmd_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {11, {"CWS A", "ixeg/733/MCP/mcp_a_cws_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {12, {"CMD B", "ixeg/733/MCP/mcp_b_cmd_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {13, {"CWS B", "ixeg/733/MCP/mcp_b_cws_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        {14, {"C/O", "ixeg/733/MCP/mcp_ias_co_act", PAP3MCPDatarefType::SET_VALUE_PHASED, 1.0}},
        // 15/16: SPD INTV and ALT INTV do not exist on this aircraft

        {17, {"CRS CAPT DEC", kCrsCaptKnob, PAP3MCPDatarefType::ADJUST_VALUE, -1.0}},
        {18, {"CRS CAPT INC", kCrsCaptKnob, PAP3MCPDatarefType::ADJUST_VALUE, 1.0}},
        {19, {"SPD DEC", kSpeedKnob, PAP3MCPDatarefType::ADJUST_VALUE, -1.0}},
        {20, {"SPD INC", kSpeedKnob, PAP3MCPDatarefType::ADJUST_VALUE, 1.0}},
        {21, {"HDG DEC", kHeadingKnob, PAP3MCPDatarefType::ADJUST_VALUE, -1.0}},
        {22, {"HDG INC", kHeadingKnob, PAP3MCPDatarefType::ADJUST_VALUE, 1.0}},
        {23, {"ALT DEC", kAltitudeKnob, PAP3MCPDatarefType::ADJUST_VALUE, -1.0}},
        {24, {"ALT INC", kAltitudeKnob, PAP3MCPDatarefType::ADJUST_VALUE, 1.0}},
        {25, {"CRS FO DEC", kCrsFoKnob, PAP3MCPDatarefType::ADJUST_VALUE, -1.0}},
        {26, {"CRS FO INC", kCrsFoKnob, PAP3MCPDatarefType::ADJUST_VALUE, 1.0}},
        {38, {"VS DEC", kVerticalSpeedKnob, PAP3MCPDatarefType::ADJUST_VALUE, -1.0}},
        {39, {"VS INC", kVerticalSpeedKnob, PAP3MCPDatarefType::ADJUST_VALUE, 1.0}},
    };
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
    if (!button || button->dataref.empty() || phase == xplm_CommandContinue) {
        return;
    }

    auto dataref = Dataref::getInstance();
    if (button->datarefType == PAP3MCPDatarefType::SET_VALUE_PHASED) {
        dataref->set<float>(button->dataref.c_str(), phase == xplm_CommandBegin ? button->value : 0.0f);
        return;
    }

    if (button->datarefType != PAP3MCPDatarefType::ADJUST_VALUE || phase != xplm_CommandBegin) {
        return;
    }

    for (ClickCounter &counter : clickCounters) {
        if (button->dataref == counter.dataref) {
            // Scheduling again while clicks are queued would keep postponing them
            if (counter.pending == 0) {
                XPLMSetFlightLoopCallbackInterval(writeNextClick, -1.0f, 1, &counter);
            }
            counter.pending += static_cast<int>(button->value);
            return;
        }
    }

    // HDG and CRS take any number of clicks at once, and the aircraft wraps them itself
    dataref->set<float>(button->dataref.c_str(), dataref->get<float>(button->dataref.c_str()) + button->value);
}

void IXEG733PAP3MCPProfile::encoderRotated(const PAP3MCPEncoderDef *encoder, int8_t delta) {
    // The hardware reports knob detents as buttons
    (void) encoder;
    (void) delta;
}

float IXEG733PAP3MCPProfile::writeNextClick(float, float, int, void *refcon) {
    auto counter = static_cast<ClickCounter *>(refcon);
    if (counter->pending == 0) {
        return 0.0f;
    }

    auto dataref = Dataref::getInstance();
    dataref->set<float>(counter->dataref, counter->next(dataref->get<float>(counter->dataref)));
    return counter->pending != 0 ? -1.0f : 0.0f;
}

void IXEG733PAP3MCPProfile::handleBankAngleSwitch(uint8_t switchByte) {
    // Bits 0x02 to 0x20 are the five positions, from the smallest angle to the largest
    for (int position = 0; position < 5; position++) {
        if (switchByte & (0x02 << position)) {
            setControl(kBankAngle, position);
            return;
        }
    }
}

void IXEG733PAP3MCPProfile::handleSwitchChanged(uint8_t byteOffset, uint8_t bitMask, bool state) {
    if (byteOffset == 0x04 && bitMask == 0x08) {
        setControl(kFlightDirectorCapt, state ? 1.0f : 0.0f);
        return;
    }
    if (byteOffset == 0x04 && bitMask == 0x20) {
        setControl(kFlightDirectorFo, state ? 1.0f : 0.0f);
        return;
    }

    // The other switches have a line per position, so only the line going high matters
    if (!state) {
        return;
    }

    // AP DISENGAGE bar: 0x04/0x80 = bar up, 0x05/0x01 = bar down
    if (byteOffset == 0x04 && bitMask == 0x80) {
        setControl(kDisengageBar, 0.0f);
        return;
    }
    if (byteOffset == 0x05 && bitMask == 0x01) {
        setControl(kDisengageBar, 1.0f);
        return;
    }

    // A/T ARM: 0x01 = ARMED line, 0x02 = DISARMED line
    if (byteOffset == 0x06 && (bitMask == 0x01 || bitMask == 0x02)) {
        bool armed = bitMask == 0x01;
        if (AppState::getInstance()->readPreference("PAP3ATSwitchType", "magnetic") == "standard") {
            // The momentary switch has no position, and the product does not know when the
            // aircraft disarms, so toggle what the aircraft has now
            armed = !Dataref::getInstance()->get<bool>(kAutothrottleArm);
        }
        setControl(kAutothrottleArm, armed ? 1.0f : 0.0f);
    }
}

void IXEG733PAP3MCPProfile::setControl(const char *dataref, float value) {
    if (Dataref::getInstance()->get<float>(dataref) != value) {
        Dataref::getInstance()->set<float>(dataref, value);
    }
}

void IXEG733PAP3MCPProfile::updateBrightness() {
    bool powered = Dataref::getInstance()->get<bool>(kPower);
    float level = std::clamp(Dataref::getInstance()->get<float>(kPanelLight), 0.0f, 1.0f);

    product->setLedBrightness(PAP3MCPLed::BACKLIGHT, powered ? static_cast<uint8_t>(level * 255) : 0);
    product->setLedBrightness(PAP3MCPLed::LCD_BACKLIGHT, powered ? 255 : 0);
    product->setLedBrightness(PAP3MCPLed::OVERALL_LED_BRIGHTNESS, powered ? 255 : 0);
}
