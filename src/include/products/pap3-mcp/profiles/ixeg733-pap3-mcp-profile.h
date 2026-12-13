#ifndef IXEG733_PAP3MCP_PROFILE_H
#define IXEG733_PAP3MCP_PROFILE_H

#include "pap3-mcp-aircraft-profile.h"

#include <array>
#include <cstdint>
#include <string>
#include <unordered_map>
#include <vector>

// A knob whose dataref is a wrapping counter. The aircraft takes one click per frame from it,
// and reads a wrap as a click the wrong way (V/S) or as 10 knots (SPD).
struct ClickCounter {
        const char *dataref = nullptr;
        int maxCount = 0;
        int pending = 0;

        // Returns the next count to write and updates pending
        float next(float count);
};

class IXEG733PAP3MCPProfile : public PAP3MCPAircraftProfile {
    private:
        std::array<ClickCounter, 3> clickCounters;

        // Writes one queued click of the ClickCounter passed as refcon per frame
        static float writeNextClick(float, float, int, void *refcon);

        void updateBrightness();
        void setControl(const char *dataref, float value);

    public:
        IXEG733PAP3MCPProfile(ProductPAP3MCP *product);
        ~IXEG733PAP3MCPProfile();

        static bool IsEligible();

        const std::vector<std::string> &displayDatarefs() const override;
        const std::unordered_map<uint16_t, PAP3MCPButtonDef> &buttonDefs() const override;
        const std::vector<PAP3MCPEncoderDef> &encoderDefs() const override;
        void updateDisplayData(PAP3MCPDisplayData &data) override;
        void buttonPressed(const PAP3MCPButtonDef *button, XPLMCommandPhase phase) override;
        void encoderRotated(const PAP3MCPEncoderDef *encoder, int8_t delta) override;

        void handleBankAngleSwitch(uint8_t switchByte) override;
        void handleSwitchChanged(uint8_t byteOffset, uint8_t bitMask, bool state) override;
};

#endif
