#include <Arduino.h>
#include <Wire.h>
#include <string.h>
#include "force_follow.h"

constexpr uint8_t kAddress = 0x40;
constexpr uint8_t kMode1 = 0x00;
constexpr uint8_t kMode2 = 0x01;
constexpr uint8_t kFirstChannel = 0x06;
constexpr uint8_t kPrescale = 0xFE;
constexpr uint8_t kAutoIncrement = 0x20;
constexpr uint8_t kSleep = 0x10;
constexpr uint8_t kFullOff = 0x10;
constexpr uint8_t k50HzPrescale = 121;
constexpr uint8_t kChannelCount = 16;
constexpr uint8_t kSensorPins[] = {A0, A1};
constexpr uint32_t kHomeSettleMs = 600;
constexpr uint16_t kSensorOpenThreshold = 3;
constexpr uint16_t kFollowDisabled = 1024;
constexpr uint32_t kFollowTimeout = 750;
constexpr uint8_t kFollowSensorOpenSamples = 12;
constexpr uint16_t kContactProbePeriod = 60;
constexpr uint16_t kContactProbeTimeout = 17000;
constexpr uint16_t kContactProbeLinkTimeout = 1500;

enum class ProbePhase : uint8_t { Idle, Home, Baseline, Search, Release };
ProbePhase probePhase = ProbePhase::Idle;
uint8_t probeChannel = 0;
uint32_t probeStarted = 0;
uint32_t probeChanged = 0;
uint32_t probeSampled = 0;
uint16_t probePulse = 0;
uint16_t probeBaselines[2] = {};
uint16_t probeContacts[2] = {};
uint32_t probeSum = 0;
uint8_t probeSamples = 0;
uint8_t probeHits = 0;
uint8_t probeLowReadings = 0;
uint32_t probeHeartbeat = 0;

enum class Motion : uint8_t { Idle, Position, Release, Follow };
Motion motion = Motion::Idle;
bool ready = false;
bool monitorPressure = false;
uint32_t lastMonitorSample = 0;
uint32_t positionStarted = 0;
uint32_t lastFeedback = 0;
FollowChannel followChannels[2];
uint32_t followUpdated = 0;
bool followNeedsOff = false;

bool writeRegister(uint8_t reg, uint8_t value) {
    Wire.beginTransmission(kAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

int readRegister(uint8_t reg) {
    Wire.beginTransmission(kAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(kAddress, uint8_t{1}) != 1) {
        return -1;
    }
    return Wire.read();
}

bool writeChannel(uint8_t channel, uint16_t counts, bool off) {
    Wire.beginTransmission(kAddress);
    Wire.write(kFirstChannel + channel * 4);
    Wire.write(uint8_t{0});
    Wire.write(uint8_t{0});
    Wire.write(static_cast<uint8_t>(counts & 0xFF));
    Wire.write(off ? kFullOff : static_cast<uint8_t>(counts >> 8));
    return Wire.endTransmission() == 0;
}

bool channelIsOff(uint8_t channel) {
    const int offHigh = readRegister(kFirstChannel + channel * 4 + 3);
    return offHigh >= 0 && (offHigh & kFullOff) != 0;
}

bool disableChannel(uint8_t channel) {
    return writeChannel(channel, 0, true) && channelIsOff(channel);
}

bool disableServos() {
    const bool firstOff = disableChannel(0);
    const bool secondOff = disableChannel(1);
    return firstOff && secondOff;
}

bool configureDriver() {
    const int mode = readRegister(kMode1);
    if (mode < 0 || (mode & 0x40) != 0 ||
        !writeRegister(kMode1, kAutoIncrement | kSleep) ||
        !writeRegister(kMode2, 0x04) ||
        !writeRegister(kPrescale, k50HzPrescale)) {
        return false;
    }
    for (uint8_t channel = 0; channel < kChannelCount; ++channel) {
        if (!disableChannel(channel)) {
            return false;
        }
    }
    if (!writeRegister(kMode1, kAutoIncrement)) {
        return false;
    }
    delayMicroseconds(600);
    return readRegister(kMode1) == kAutoIncrement &&
           readRegister(kMode2) == 0x04 &&
           readRegister(kPrescale) == k50HzPrescale;
}

uint16_t readPressure(uint8_t channel) {
    const uint8_t pin = kSensorPins[channel];
    analogRead(pin);
    return 1023 - analogRead(pin);
}

void finishContactProbe(const __FlashStringHelper* error = nullptr) {
    probePhase = ProbePhase::Idle;
    if (!disableServos()) {
        ready = false;
        Serial.println(F("ERR OFF_UNCONFIRMED TURN_SERVO_POWER_OFF"));
        return;
    }
    if (error) {
        Serial.println(error);
    } else {
        Serial.print(F("CONTACT,"));
        Serial.print(probeContacts[0]);
        Serial.print(',');
        Serial.print(probeContacts[1]);
        Serial.print(',');
        Serial.print(probeBaselines[0]);
        Serial.print(',');
        Serial.println(probeBaselines[1]);
    }
    Serial.println(F("OK OFF"));
}

bool moveProbe(uint16_t pulse, ProbePhase phase, uint32_t now) {
    if (!writeChannel(probeChannel, pulse, false)) {
        ready = false;
        finishContactProbe(F("ERR PWM_WRITE"));
        return false;
    }
    probePulse = pulse;
    probePhase = phase;
    probeChanged = now;
    return true;
}

void startContactProbe() {
    probeChannel = 0;
    probeContacts[0] = probeContacts[1] = 0;
    probeStarted = millis();
    probeHeartbeat = probeStarted;
    if (moveProbe(kPositionMin, ProbePhase::Home, probeStarted)) {
        Serial.println(F("OK CONTACT START"));
    }
}

void updateContactProbe(uint32_t now) {
    if (now - probeHeartbeat >= kContactProbeLinkTimeout) {
        finishContactProbe(F("ERR CONTACT_LINK_LOST"));
        return;
    }
    if (now - probeStarted >= kContactProbeTimeout) {
        finishContactProbe(F("ERR CONTACT_TIMEOUT"));
        return;
    }
    switch (probePhase) {
    case ProbePhase::Idle:
        return;
    case ProbePhase::Home:
        if (now - probeChanged >= kHomeSettleMs) {
            probeSum = probeSamples = 0;
            probeSampled = now;
            probePhase = ProbePhase::Baseline;
        }
        return;
    case ProbePhase::Baseline:
        if (now - probeSampled >= kFollowPeriod) {
            probeSampled = now;
            probeSum += readPressure(probeChannel);
            if (++probeSamples == 10) {
                const uint16_t baseline = (probeSum + 5) / 10;
                if (baseline < kSensorOpenThreshold || baseline > 1023 - kFollowContactRise) {
                    finishContactProbe(F("ERR CONTACT_BASELINE"));
                    return;
                }
                probeBaselines[probeChannel] = baseline;
                probeHits = probeLowReadings = 0;
                moveProbe(kPositionMin + 2, ProbePhase::Search, now);
            }
        }
        return;
    case ProbePhase::Search: {
        if (now - probeChanged < kContactProbePeriod) return;
        probeChanged = now;
        const uint16_t pressure = readPressure(probeChannel);
        if (pressure < kSensorOpenThreshold) {
            probeHits = 0;
            if (++probeLowReadings >= 3) finishContactProbe(F("ERR CONTACT_SENSOR_LOST"));
            return;
        }
        probeLowReadings = 0;
        if (contactDetected(probeBaselines[probeChannel], pressure)) {
            if (++probeHits == 2) {
                probeContacts[probeChannel] = probePulse;
                moveProbe(kPositionMin, ProbePhase::Release, now);
            }
        } else if (probePulse == kPositionMax) {
            moveProbe(kPositionMin, ProbePhase::Release, now);
        } else {
            probeHits = 0;
            moveProbe(min(kPositionMax, static_cast<uint16_t>(probePulse + 2)), ProbePhase::Search, now);
        }
        return;
    }
    case ProbePhase::Release:
        if (now - probeChanged < kHomeSettleMs) return;
        if (probeChannel == 1) {
            finishContactProbe();
        } else if (disableChannel(probeChannel)) {
            probeChannel = 1;
            moveProbe(kPositionMin, ProbePhase::Home, now);
        } else {
            ready = false;
            finishContactProbe(F("ERR PWM_WRITE"));
        }
        return;
    }
}

bool stopMotion() {
    motion = Motion::Idle;
    if (disableServos()) {
        Serial.println(F("OK OFF"));
        return true;
    }
    ready = false;
    Serial.println(F("ERR OFF_UNCONFIRMED TURN_SERVO_POWER_OFF"));
    return false;
}

bool validFollowTargets(uint16_t first, uint16_t second) {
    return first <= kFollowDisabled && second <= kFollowDisabled &&
           (first != kFollowDisabled || second != kFollowDisabled);
}

bool parseFields(const char* input, uint16_t* values, uint8_t count) {
    for (uint8_t i = 0; i < count; ++i) {
        uint16_t value = 0;
        uint8_t digits = 0;
        while (*input >= '0' && *input <= '9' && digits < 4) {
            value = value * 10 + (*input++ - '0');
            ++digits;
        }
        if (digits == 0 || *input != (i + 1 < count ? ' ' : '\0')) return false;
        values[i] = value;
        if (i + 1 < count) ++input;
    }
    return true;
}

bool updateFollowTargets(const char* input) {
    uint16_t targets[2];
    if (!parseFields(input, targets, 2) || !validFollowTargets(targets[0], targets[1])) return false;
    if (motion == Motion::Follow) {
        followChannels[0].target = targets[0];
        followChannels[1].target = targets[1];
        followUpdated = millis();
    }
    return true;
}

void setFollowTargets(const char* input) {
    uint16_t targets[6];
    const uint16_t* baselines = targets + 2;
    const uint16_t* contacts = targets + 4;
    if (!parseFields(input, targets, 6) || !validFollowTargets(targets[0], targets[1]) ||
        baselines[0] >= kFollowDisabled || baselines[1] >= kFollowDisabled ||
        (contacts[0] != 0 && (contacts[0] < kPositionMin || contacts[0] > kPositionMax)) ||
        (contacts[1] != 0 && (contacts[1] < kPositionMin || contacts[1] > kPositionMax))) {
        Serial.println(F("ERR FOLLOW_TARGET"));
        return;
    }
    if (!ready || followNeedsOff || probePhase != ProbePhase::Idle ||
        (motion != Motion::Idle && motion != Motion::Follow)) {
        Serial.println(F("ERR NOT_IDLE"));
        return;
    }
    if (motion == Motion::Idle) {
        if (!channelIsOff(0) || !channelIsOff(1)) {
            ready = false;
            Serial.println(F("ERR OFF_UNCONFIRMED TURN_SERVO_POWER_OFF"));
            return;
        }
        motion = Motion::Follow;
        for (uint8_t channel = 0; channel < 2; ++channel) {
            followChannels[channel] = makeFollowChannel(targets[channel], baselines[channel], contacts[channel]);
        }
        lastFeedback = millis();
        Serial.println(F("OK FOLLOW"));
    }
    followChannels[0].target = targets[0];
    followChannels[1].target = targets[1];
    followUpdated = millis();
}

void updateFollow(uint32_t now) {
    if (now - followUpdated >= kFollowTimeout) {
        Serial.println(F("RESULT FOLLOW_LINK_LOST"));
        followNeedsOff = true;
        stopMotion();
        return;
    }
    if (now - lastFeedback < kFollowPeriod) {
        return;
    }
    lastFeedback = now;
    // Sample both sensors before either PWM write. Report these exact readings.
    const uint16_t samples[] = {readPressure(0), readPressure(1)};
    for (uint8_t channel = 0; channel < 2; ++channel) {
        FollowChannel& control = followChannels[channel];
        if (control.target == kFollowDisabled) {
            control.lowReadings = 0;
            if (control.driving && !disableChannel(channel)) {
                followNeedsOff = true;
                stopMotion();
                return;
            }
            control.driving = false;
            continue;
        }
        const uint16_t pressure = samples[channel];
        if (pressure < kSensorOpenThreshold) {
            control.contactHits = control.unloadedHits = 0;
            if (++control.lowReadings >= kFollowSensorOpenSamples) {
                Serial.print(F("RESULT FOLLOW_SENSOR_LOST A"));
                Serial.println(channel);
                followNeedsOff = true;
                stopMotion();
                return;
            }
            continue;
        }
        control.lowReadings = 0;
        const uint16_t next = nextFollowPulse(control, pressure);
        if ((!control.driving || next != control.pulse) && !writeChannel(channel, next, false)) {
            stopMotion();
            ready = false;
            Serial.println(F("ERR PWM_WRITE"));
            return;
        }
        control.pulse = next;
        control.driving = true;
    }
    // One line per tick, even when both contact estimates change together.
    // The longest line occupies 55 bytes including CRLF.
    if (Serial.availableForWrite() >= 55) {
        Serial.print(F("FOLLOW,"));
        Serial.print(followChannels[0].pulse);
        Serial.print(',');
        Serial.print(followChannels[1].pulse);
        Serial.print(',');
        Serial.print(samples[0]);
        Serial.print(',');
        Serial.print(samples[1]);
        Serial.print(',');
        Serial.print(followChannels[0].target);
        Serial.print(',');
        Serial.print(followChannels[1].target);
        Serial.print(',');
        Serial.print(now);
        Serial.print(',');
        Serial.print(followChannels[0].contactPulse);
        Serial.print(',');
        Serial.println(followChannels[1].contactPulse);
    }
}

void startPosition(uint8_t channel, uint16_t pulse) {
    if (!writeChannel(channel, pulse, false)) {
        stopMotion();
        ready = false;
        Serial.println(F("ERR PWM_WRITE"));
        return;
    }
    motion = Motion::Position;
    positionStarted = millis();
    Serial.print(pulse == kPositionMin ? F("OK ALIGN CH") : F("OK POSITION CH"));
    Serial.println(channel);
}

void releaseBoth() {
    const bool firstWritten = writeChannel(0, kPositionMin, false);
    const bool secondWritten = writeChannel(1, kPositionMin, false);
    if (!firstWritten || !secondWritten) {
        Serial.println(F("ERR PWM_WRITE"));
        stopMotion();
        ready = false;
        return;
    }
    motion = Motion::Release;
    positionStarted = millis();
}

void command(const char* input) {
    if (strncmp(input, "target ", 7) == 0) {
        if (!updateFollowTargets(input + 7)) Serial.println(F("ERR FOLLOW_TARGET"));
        return;
    }
    if (strncmp(input, "follow ", 7) == 0) {
        setFollowTargets(input + 7);
        return;
    }
    if (strcmp(input, "heartbeat") == 0) {
        probeHeartbeat = millis();
        return;
    }
    if (strcmp(input, "monitor") == 0) {
        monitorPressure = true;
        return;
    }
    if (strcmp(input, "status") == 0) {
        if (!ready) {
            Serial.println(F("ERR PCA9685"));
        } else if (motion != Motion::Idle || probePhase != ProbePhase::Idle) {
            Serial.println(F("OK ACTIVE"));
        } else if (channelIsOff(0) && channelIsOff(1)) {
            Serial.println(F("OK PCA9685 0x40 50HZ CH0_OFF CH1_OFF"));
        } else {
            ready = false;
            Serial.println(F("ERR OFF_UNCONFIRMED TURN_SERVO_POWER_OFF"));
        }
        return;
    }
    if (strcmp(input, "off") == 0) {
        followNeedsOff = false;
        if (probePhase != ProbePhase::Idle) {
            finishContactProbe(F("ERR CONTACT_CANCELLED"));
        } else {
            stopMotion();
        }
        return;
    }
    const bool align = strcmp(input, "align0") == 0 || strcmp(input, "align1") == 0;
    const bool pull = strcmp(input, "pull0") == 0 || strcmp(input, "pull1") == 0;
    const bool release = strcmp(input, "release") == 0;
    const bool probe = strcmp(input, "contact") == 0;
    if (!align && !pull && !release && !probe) {
        Serial.println(F("ERR COMMAND"));
        return;
    }
    if (!ready || motion != Motion::Idle || probePhase != ProbePhase::Idle) {
        Serial.println(F("ERR NOT_IDLE"));
        return;
    }
    if (!channelIsOff(0) || !channelIsOff(1)) {
        ready = false;
        Serial.println(F("ERR OFF_UNCONFIRMED TURN_SERVO_POWER_OFF"));
        return;
    }
    if (probe) {
        startContactProbe();
    } else if (release) {
        releaseBoth();
    } else if (align) {
        startPosition(input[5] - '0', kPositionMin);
    } else {
        startPosition(input[4] - '0', kPositionMax);
    }
}

void setup() {
    Serial.begin(115200);
    pinMode(A0, INPUT_PULLUP);
    pinMode(A1, INPUT_PULLUP);
    Wire.begin();
    Wire.setClock(100000);
    Wire.setWireTimeout(25000, true);
    ready = configureDriver();
    if (!ready) {
        Serial.println(F("ERR PCA9685 INIT"));
    }
}

void loop() {
    const uint32_t now = millis();
    if (motion == Motion::Follow) {
        updateFollow(now);
    } else if (motion != Motion::Idle && now - positionStarted >= kHomeSettleMs) {
        const bool releasing = motion == Motion::Release;
        if (stopMotion() && releasing) Serial.println(F("OK RELEASED"));
    }
    if (probePhase != ProbePhase::Idle) updateContactProbe(now);
    if (monitorPressure && motion != Motion::Follow && now - lastMonitorSample >= 80 && Serial.availableForWrite() >= 20) {
        lastMonitorSample = now;
        Serial.print(F("PRESSURE,"));
        Serial.print(readPressure(0));
        Serial.print(',');
        Serial.println(readPressure(1));
    }

    static char input[40];
    static uint8_t length = 0;
    static bool overflow = false;
    if (!Serial.available()) {
        return;
    }
    const char byte = Serial.read();
    if (byte == '\n') {
        if (!overflow && length > 0) {
            input[length] = '\0';
            command(input);
        }
        length = 0;
        overflow = false;
    } else if (byte != '\r' && !overflow) {
        if (length < sizeof(input) - 1) {
            input[length++] = byte;
        } else {
            overflow = true;
        }
    }
}
