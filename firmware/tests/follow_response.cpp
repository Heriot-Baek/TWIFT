// Native regression test. Model the servo as a delayed, rate-limited spring.
// ADC counts and PWM positions here are synthetic, not a measured force model.
#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#ifdef BASELINE
#include "legacy.h"
#else
#include "../uno_servo_check/force_follow.h"
#endif

struct Trial {
    int riseMs, overshoot, holdError, releaseMs, minRemaining;
};

Trial run(int demand, float stiffness, int delay, int shift, bool trace = false) {
    const int zero = 11;
    const int touch = 272;
    const int calibration = touch + std::lround(8 / stiffness) + shift;
    FollowChannel c = makeFollowChannel(0, zero, calibration);
    int commands[200] = {};
    float position = kPositionMin;
    int first90 = 100, peak = 0, sum = 0, released = 100, minRemaining = 100;
    for (int t = 0; t < 160; ++t) {
        int command = t >= delay ? commands[t - delay] : kPositionMin;
        position += std::clamp((command - position) * 0.65f, -19.0f, 19.0f);
        const int force = std::max(0, static_cast<int>(std::lround((position-touch)*stiffness)));
        // Repeatable small measurement noise.
        int measured = zero + force + (t*17 % 5) - 2;
        c.target = t < 100 ? zero + demand : 0;
        int next = nextFollowPulse(c, measured);
        assert(next >= kPositionMin && next <= kPositionMax);
        if (t >= 100) assert(next <= c.pulse);
        if (trace) std::printf("%4d ms load %3d measured %3d command %3d contact %3d\n",
                               t*20, force, measured-zero, next, c.contactPulse);
        commands[t] = c.pulse = next;
        if (t < 100) {
            if (force >= demand * 0.9f) first90 = std::min(first90, t);
            peak = std::max(peak, force);
            if(t >= 60) sum += std::abs(demand-force);
        } else {
            if (force <= demand * 0.1f) released = std::min(released, t-100);
            if (next == kPositionMin) minRemaining = std::min(minRemaining, t-100);
        }
    }
    assert(minRemaining < 20);
    return {first90*20, std::max(0,peak-demand), sum, released*20, minRemaining};
}

#ifndef BASELINE
void checkTransitions() {
    // An isolated low sensor sample must not trigger a pull while loaded.
    auto c = makeFollowChannel(71, 11, 270);
    c.pulse = 295;
    for (auto& pulse : c.history) pulse = c.pulse;
    c.inContact = true;
    c.filtered = 71;
    assert(nextFollowPulse(c, 25) == 295);
    assert(nextFollowPulse(c, 71) == 295);
    c.target = 24;
    assert(nextFollowPulse(c, 71) < 295);
    c.target = 0;
    assert(nextFollowPulse(c, 25) == 295 - kFollowReleaseStep);

    // No fast approach without a measured contact. Do not change the other
    // finger's learned contact, and do not wind up at either end of travel.
    auto other = makeFollowChannel(20, 11, 0);
    assert(nextFollowPulse(other, 11) <= kPositionMin + 6);
    for (int t = 0; t < 300; ++t) other.pulse = nextFollowPulse(other, 11);
    assert(other.pulse == kPositionMax && other.correction == 0);
    other.target = 0;
    for (int t = 0; t < 15; ++t) other.pulse = nextFollowPulse(other, 11);
    assert(other.pulse == kPositionMin && other.correction == 0);
    assert(c.contactPulse == 270);

    // Confirmed late contact advances calibration by at most three counts.
    auto late = makeFollowChannel(65, 11, 253);
    late.pulse = 300;
    late.history[0] = 298;
    assert(nextFollowPulse(late, 22) == 300);
    assert(late.contactPulse == 253);
    nextFollowPulse(late, 25);
    assert(late.contactPulse == 256);
    auto early = makeFollowChannel(65, 11, 300);
    early.pulse = 275;
    early.history[0] = 272;
    assert(nextFollowPulse(early, 22) == 275);
    assert(nextFollowPulse(early, 23) < 275);
    assert(early.contactPulse == 272);
}
#endif

int main(int argc, char** argv) {
#ifndef BASELINE
    checkTransitions();
#endif
    if (argc == 5) {
        run(std::atoi(argv[1]), std::atof(argv[2]), std::atoi(argv[3]), std::atoi(argv[4]), true);
        return 0;
    }
    const bool csv = argc == 2 && std::strcmp(argv[1], "--csv") == 0;
    if (csv) {
        std::puts("demand_adc,stiffness_adc_per_pwm,delay_ms,contact_shift_pwm,"
                  "t90_ms,peak_excess_adc,hold_mae_adc,release_to_10_ms");
    }
    int totalRise = 0, totalExcess = 0, totalRelease = 0, totalCount = 0;
    for (int d : {12, 30, 60, 120}) {
        int rise = 0, overshoot = 0, worst = 0, error = 0, release = 0, count = 0, missed = 0;
        for (float gain : {1.0f, 2.5f, 5.0f}) {
            for (int lag : {1, 2, 3}) {
                for (int shift : {-10, 0, 10}) {
                    auto x = run(d, gain, lag, shift);
                    if (csv) {
                        std::printf("%d,%.1f,%d,%d,%d,%d,%.3f,%d\n",
                                    d, gain, lag * 20, shift, x.riseMs, x.overshoot,
                                    x.holdError / 40.0, x.releaseMs);
                    }
                    rise += x.riseMs;
                    missed += x.riseMs == 2000;
                    overshoot += x.overshoot;
                    worst = std::max(worst, x.overshoot);
                    error += x.holdError;
                    release += x.releaseMs;
                    ++count;
                }
            }
        }
#ifndef BASELINE
        assert(!missed && rise < 500 * count);
        assert(overshoot < 4 * count && worst <= 20);
        assert(error < 2 * 40 * count);
#endif
        totalRise += rise;
        totalExcess += overshoot;
        totalRelease += release;
        totalCount += count;
        if (csv) continue;
        std::printf("demand %3d ADC | mean t90 %5.0f ms (%d missed) | mean excess %5.2f ADC (max %d) | hold MAE %5.2f ADC | t10 %3.0f ms\n",
                    d, double(rise)/count, missed, double(overshoot)/count, worst, double(error)/count/40, double(release)/count);
    }
    if (csv) return 0;
    std::printf("%d trials | mean t90 %.2f ms | mean excess %.3f ADC | mean release to 10%% %.2f ms\n",
                totalCount, double(totalRise)/totalCount, double(totalExcess)/totalCount, double(totalRelease)/totalCount);
    return 0;
}
