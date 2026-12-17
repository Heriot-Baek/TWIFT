#pragma once

#include <stdint.h>

// At 50 Hz, 205 is release and 410 is the calibrated end of travel.
constexpr uint16_t kPositionMin = 205;
constexpr uint16_t kPositionMax = 410;
constexpr uint16_t kFollowContactRise = 8;
constexpr int16_t kFollowReleaseStep = 18;
constexpr uint32_t kFollowPeriod = 20;

struct FollowChannel {
    uint16_t target;
    uint16_t baseline;
    uint16_t pulse;
    uint16_t contactPulse;
    uint16_t contactCandidate;
    uint16_t history[5];  // Most recent prior PWM first
    uint8_t lowReadings;
    uint8_t contactHits;
    uint8_t unloadedHits;
    bool driving;
    bool inContact;
    float filtered;
    float rate;
    float correction;
    float stiffness;
    uint8_t damping;
    bool dip;
    bool earlyContact;
};

inline FollowChannel makeFollowChannel(uint16_t target, uint16_t baseline, uint16_t contact) {
    FollowChannel c = {};
    c.target = target;
    c.baseline = baseline;
    c.pulse = kPositionMin;
    for (uint16_t& pulse : c.history) pulse = kPositionMin;
    c.contactPulse = contact;
    c.filtered = baseline;
    c.stiffness = 3.2f;
    return c;
}

inline bool contactDetected(uint16_t baseline, uint16_t pressure) {
    return pressure >= baseline + kFollowContactRise;
}

inline int16_t limitStep(int16_t value, int16_t lo, int16_t hi) {
    return value < lo ? lo : value > hi ? hi : value;
}

// A sensor hit follows the command by one or more frames. Learn from the
// preceding command, not the end of the approach ramp. Accept earlier contact
// quickly, but never extend the next fast approach by more than 3 PWM counts.
inline void observeFollowContact(FollowChannel& c, uint16_t pressure) {
    c.earlyContact = false;
    if (c.inContact) {
        if (pressure > c.baseline + kFollowContactRise / 2) c.unloadedHits = 0;
        else if (++c.unloadedHits >= 3) c.inContact = false;
        return;
    }
    if (c.target <= c.baseline + 3 || !contactDetected(c.baseline, pressure)) {
        c.contactHits = 0;
        return;
    }
    if (++c.contactHits == 1) {
        c.contactCandidate = c.history[0] < c.pulse ? c.history[0] : c.pulse;
        return;
    }
    c.inContact = true;
    c.unloadedHits = c.contactHits = 0;
    int16_t delta = static_cast<int16_t>(c.contactCandidate) - static_cast<int16_t>(c.contactPulse);
    c.earlyContact = c.contactPulse && delta < -4;
    if (!c.contactPulse || delta < 0) c.contactPulse = c.contactCandidate;
    else c.contactPulse += limitStep((delta + 2) / 4, 0, 3);
}

// Traverse calibrated slack independently of the requested force. Decelerate
// before the first expected load, even when the target is a light touch.
inline int16_t approachStep(const FollowChannel& c, int16_t demand) {
    const int16_t remaining = static_cast<int16_t>(c.contactPulse) - static_cast<int16_t>(c.pulse);
    if (c.contactPulse && remaining > 16) return limitStep(remaining - 16, 1, 18);
    if (c.contactPulse && remaining > 10) return limitStep(remaining - 10, 1, 6);
    return limitStep((demand + 8) / 19, 1, 6);
}

inline int16_t followStep(FollowChannel& c, uint16_t pressure) {
    // A one-frame ADC dropout on an already loaded cable must not command
    // another pull. Real unloading is accepted on the very next reading.
    const bool suddenDip = c.target > c.baseline + 3 && !c.dip && c.inContact &&
                           pressure + 8 < c.filtered && c.target >= c.filtered - 4;
    c.dip = suddenDip;
    if (suddenDip) {
        c.correction = 0;
        return 0;
    }
    const float change = 0.72f * (pressure - c.filtered);
    c.filtered += change;
    c.rate += 0.55f * (change - c.rate);
    const int16_t demand = static_cast<int16_t>(c.target) - static_cast<int16_t>(c.baseline);
    if (demand <= 3) {
        c.correction = 0;
        c.damping = 0;
        return -kFollowReleaseStep;
    }

    if (c.damping) --c.damping;
    const int16_t excess = static_cast<int16_t>(pressure) - static_cast<int16_t>(c.target);
    if (c.earlyContact || (!c.damping && change > 6 && excess > 3)) {
        if (pressure > c.target) c.damping = 25;
        c.correction = 0;
        if (c.pulse >= c.history[0]) return -limitStep(2 + excess / 12, 2, 8);
    }
    // A rising overshoot gets 500 ms of smaller corrections. Estimate each
    // finger's ADC/PWM independently, using delayed travel after contact.
    if (pressure > c.target + 4 && change > 2.0f) c.damping = 25;
    const int16_t travel = static_cast<int16_t>(c.history[2]) - static_cast<int16_t>(c.contactPulse);
    if (c.inContact && c.contactPulse && travel >= 8 && c.filtered > c.baseline + 12) {
        float local = (c.filtered - c.baseline - 5) / travel;
        local = local < 1.65f ? 1.65f : local > 6.0f ? 6.0f : local;
        c.stiffness += 0.4f * (local - c.stiffness);
    }
    const float gain = c.damping ? 10.0f : c.stiffness;
    const float error = c.target - c.filtered;
    const float band = demand < 30 ? 1.0f : 2.0f;
    if (!c.inContact && !c.contactHits && pressure <= c.baseline + 4 && c.filtered <= c.baseline + 4) {
        c.correction = 0;
        if (error <= band || pressure >= c.target) return 0;
        return c.damping ? 1 : approachStep(c, demand);
    }

    // Account for the last 60 ms of travel (100 ms during damping).
    // Use measured slope only for braking. A falling signal alone cannot pull.
    const uint16_t delayed = c.history[c.damping ? 4 : 2];
    const int16_t pending = static_cast<int16_t>(c.pulse) - static_cast<int16_t>(delayed);
    float predicted = error;
    if (error > 0) {
        if (c.rate > 0) predicted -= 0.85f * c.rate;
        if (pending > 0) predicted -= gain * pending;
    } else {
        if (c.rate < 0) predicted -= 0.85f * c.rate;
        if (pending < 0) predicted -= gain * pending;
    }
    if (error > band && predicted > 0 && pressure < c.target && !c.contactHits) {
        if (c.correction < 0) c.correction = 0;
    } else if (error < -band && predicted < 0 && pressure > c.target) {
        if (c.correction > 0) c.correction = 0;
    } else {
        c.correction = 0;
        return 0;
    }
    // Carry sub-PWM corrections only while they keep the same direction.
    // No accumulated demand at a travel limit or inside the holding band.
    c.correction += predicted * (0.80f / gain);
    const int16_t step = limitStep(static_cast<int16_t>(c.correction), -10, 9);
    if (step <= -10 || step >= 9) c.correction = 0;
    else c.correction -= step;
    return step;
}

inline int16_t nextFollowPulse(FollowChannel& c, uint16_t pressure) {
    observeFollowContact(c, pressure);
    const int16_t requested = static_cast<int16_t>(c.pulse) + followStep(c, pressure);
    const int16_t next = limitStep(requested, kPositionMin, kPositionMax);
    if (next == kPositionMin || next == kPositionMax) c.correction = 0;
    for (uint8_t i = 4; i > 0; --i) c.history[i] = c.history[i - 1];
    c.history[0] = c.pulse;
    return next;
}
