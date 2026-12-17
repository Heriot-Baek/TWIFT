#pragma once
#include <stdint.h>
#include <algorithm>
using std::min;
using std::max;
#define constrain(x,lo,hi) ((x)<(lo)?(lo):((x)>(hi)?(hi):(x)))
constexpr uint16_t kPositionMin = 205;
constexpr uint16_t kPositionMax = 410;
constexpr uint32_t kHomeSettleMs = 600;
constexpr uint32_t kTrackingPeriod = 150;
constexpr uint32_t kTrackingHeartbeatTimeout = 2000;
constexpr uint16_t kSensorOpenThreshold = 3;
constexpr uint8_t kSensorOpenSamples = 5;
constexpr uint16_t kFollowDisabled = 1024;
constexpr uint32_t kFollowTimeout = 750;
constexpr uint32_t kFollowPeriod = 20;
constexpr uint32_t kFollowReportPeriod = 40;
constexpr uint8_t kFollowSensorOpenSamples = 12;
constexpr int16_t kFollowPressureBand = 4;
constexpr uint16_t kFollowContactRise = 8;
constexpr int16_t kFollowApproachMax = 10;
constexpr int16_t kFollowContactMax = 6;
constexpr int16_t kFollowReleaseStep = 12;
constexpr uint16_t kContactApproachMargin = 24;
struct FollowChannel {
    uint16_t target;
    uint16_t baseline;
    uint16_t pulse;
    float filtered;
    uint8_t lowReadings;
    bool driving;
    uint16_t contactPulse;
    uint16_t contactCandidate;
    uint8_t contactHits;
    uint8_t unloadedHits;
    bool inContact;
    bool backingOff;
};

bool contactDetected(uint16_t baseline, uint16_t pressure) {
    return pressure >= baseline + kFollowContactRise;
}

void observeFollowContact(FollowChannel& control, uint8_t channel, uint16_t pressure) {
    control.backingOff = false;
    if (control.inContact) {
        if (pressure <= control.baseline + kFollowContactRise / 2) {
            if (++control.unloadedHits >= 3) control.inContact = false;
        } else {
            control.unloadedHits = 0;
        }
        return;
    }
    if (control.target == 0 || !contactDetected(control.baseline, pressure)) {
        control.contactHits = 0;
        return;
    }
    if (control.contactHits++ == 0) {
        control.contactCandidate = control.pulse;
        return;
    }
    control.inContact = true;
    control.unloadedHits = 0;
    control.contactHits = 0;
    control.backingOff = control.contactPulse && control.contactCandidate + 3 < control.contactPulse;
    control.contactPulse = control.contactCandidate;

}

int16_t followStep(FollowChannel& control, uint16_t pressure) {
    const float previous = control.filtered;
    control.filtered += 0.6f * (pressure - previous);
    if (control.target == 0) {
        return -kFollowReleaseStep;
    }
    if (control.backingOff) return -3;
    if (!control.inContact && control.contactHits) return 0;
    const float error = control.target - control.filtered;
    const float rate = control.filtered - previous;
    // Estimate where measured force will be after two extra PWM frames.
    const float predictedError = error - constrain(2.0f * rate, -32.0f, 32.0f);
    if (pressure > control.target + kFollowPressureBand && rate > 0 && predictedError < -kFollowPressureBand) {
        return -min(kFollowContactMax, static_cast<int16_t>(1 + (pressure - control.target) / 12));
    }
    if (error > kFollowPressureBand && predictedError > 0 && pressure < control.target) {
        if (!control.inContact && max(static_cast<float>(pressure), control.filtered) <= control.baseline + kFollowContactRise) {
            const int16_t demand = static_cast<int16_t>(control.target) - control.baseline;
            const int16_t step = min(kFollowApproachMax, static_cast<int16_t>(2 + max(int16_t{0}, demand) / 16));
            if (control.contactPulse == 0 || demand < 16) return step;
            const int16_t remaining = static_cast<int16_t>(control.contactPulse) - control.pulse;
            if (remaining <= 0) return step;
            if (remaining <= kContactApproachMargin) return min(int16_t{3}, step);
            return min(static_cast<int16_t>(remaining - kContactApproachMargin), static_cast<int16_t>(step * 2));
        }
        return min(kFollowContactMax, static_cast<int16_t>(1 + predictedError / 12));
    }
    if (error < -kFollowPressureBand && predictedError < 0 && pressure > control.target) {
        return -min(kFollowContactMax, static_cast<int16_t>(1 - predictedError / 12));
    }
    return 0;
}


FollowChannel makeFollowChannel(uint16_t target, uint16_t baseline, uint16_t contact) {
    return {target, baseline, kPositionMin, static_cast<float>(baseline),
            0, false, contact, 0, 0, 0, false, false};
}
int16_t nextFollowPulse(FollowChannel &control, uint16_t pressure) {
    observeFollowContact(control, 0, pressure);
    int delta = followStep(control,pressure);
    return constrain(control.pulse+delta,kPositionMin,kPositionMax);
}
