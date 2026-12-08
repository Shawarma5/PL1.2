#include "speed.h"

#include <cmath>

#include "encoder.hpp"
#include "pico/stdlib.h"

namespace speed {
namespace {

constexpr int kFull = 62500;
constexpr float kMinRpm = 60;    // slower than this isn't reliable (motors stall below ~30%)
constexpr float kMaxRpm = 170;   // the slowest wheel tops out around 179

// rpm the wheels reach at each % of power (BR sweep 11/21), used as the starting guess
constexpr float kCurveRpm[] = {0, 63, 100, 119, 134, 150, 156, 168, 179};
constexpr float kCurvePct[] = {0, 30, 40, 50, 60, 70, 80, 90, 100};
constexpr int kCurveN = 9;

constexpr uint32_t kPeriodUs = 50000;   // correct every 50 ms
constexpr uint32_t kSettleUs = 600000;  // let the wheels spin up before correcting
constexpr uint32_t kCoastUs = 100000;   // pause when a wheel changes direction
constexpr float kKp = 100;              // power levels per rpm of error
constexpr float kKi = 500;              // power levels per rpm of error per second
constexpr float kTrimMax = 20000;       // most the correction can add or remove (about 32%)
constexpr float kTrimMaxHeavy = 31250;  // same for heavy moves (strafing): up to +50%, so it can reach full power
constexpr float kSuspectPct = 35;       // FL this far off the others = don't trust its reading
constexpr uint32_t kDeadUs = 1500000;   // a wheel showing no movement this long after starting = stop everything
constexpr float kMaxRealRpm = 200;      // the motors top out around 180 rpm: a faster reading is encoder noise
constexpr float kHeavyFloor = 0.75f;    // strafing: no wheel below 75% of the others' average power

bool on = false;
float targets[4] = {0, 0, 0, 0};
float trim[4] = {0, 0, 0, 0};
int out[4] = {0, 0, 0, 0};
uint32_t last_us = 0;
uint32_t start_us = 0;
uint32_t coast_until = 0;
uint32_t moving_us[4] = {0, 0, 0, 0};  // last time each wheel showed movement
int fault_wheel = -1;
bool heavy = false;  // set by set_targets(..., boost = true), kept through change()
bool brake_zero = false;  // wheels with a 0 target brake instead of coasting
bool braking = false;     // brake(): all four braking until brake_until
bool brake_new = false;
uint32_t brake_until = 0;

float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

float limit(float rpm) {
    if (rpm == 0) return 0;
    const float mag = clampf(std::fabs(rpm), kMinRpm, kMaxRpm);
    return rpm < 0 ? -mag : mag;
}

float feedforward(float rpm) {
    for (int i = 1; i < kCurveN; i++) {
        if (rpm <= kCurveRpm[i]) {
            const float f = (rpm - kCurveRpm[i - 1]) / (kCurveRpm[i] - kCurveRpm[i - 1]);
            return (kCurvePct[i - 1] + f * (kCurvePct[i] - kCurvePct[i - 1])) * kFull / 100;
        }
    }
    return kFull;
}

// fresh = the kind of move changed (straight <-> strafe): every wheel starts its correction over
void begin(const float rpm[4], bool boost, bool fresh) {
    const uint32_t now = time_us_32();
    bool flips = false;
    for (int i = 0; i < 4; i++) {
        const float t = limit(rpm[i]);
        const int o = out[i] == kBrake ? 0 : out[i];
        if (o != 0 && t != 0 && ((t > 0) != (o > 0))) flips = true;
        // a wheel starting up or changing direction: start the correction fresh
        // (or, with boost, at the top so it gets a strong push and matching brings it down)
        if (!on || fresh || (t > 0) != (targets[i] > 0)) trim[i] = (boost && t != 0) ? kTrimMax : 0;
        targets[i] = t;
    }
    if (flips) coast_until = now + kCoastUs;
    if (!on || flips) {
        start_us = now + (flips ? kCoastUs : 0);
        for (int i = 0; i < 4; i++) moving_us[i] = start_us;
    }
    on = true;
    braking = false;
    last_us = now - kPeriodUs;  // update right away
}

}  // namespace

void start(float rpm) {
    const float t[4] = {rpm, rpm, rpm, rpm};
    const bool fresh = heavy;
    heavy = false;
    brake_zero = false;
    begin(t, false, fresh);
}

void set_targets(const float rpm[4], bool boost, bool brake_zeros) {
    const bool fresh = heavy != boost;
    heavy = boost;
    brake_zero = brake_zeros;
    begin(rpm, boost, fresh);
}

void brake(uint32_t ms) {
    for (int i = 0; i < 4; i++) {
        targets[i] = 0;
        trim[i] = 0;
        out[i] = kBrake;
    }
    on = true;
    braking = true;
    brake_new = true;
    brake_until = time_us_32() + ms * 1000;
}

void change(float delta) {
    if (!on) return;
    float t[4];
    for (int i = 0; i < 4; i++) {
        if (targets[i] == 0) t[i] = 0;
        else t[i] = targets[i] > 0 ? targets[i] + delta : targets[i] - delta;
    }
    begin(t, false, false);
}

void stop() {
    on = false;
    braking = false;
    for (int i = 0; i < 4; i++) {
        targets[i] = 0;
        trim[i] = 0;
        out[i] = 0;
    }
}

bool active() { return on; }
int fault() { return fault_wheel; }
void clear_fault() { fault_wheel = -1; }
float target(int w) { return targets[w]; }
int level(int w) { return out[w]; }

bool update() {
    if (!on) return false;
    const uint32_t now = time_us_32();
    if (braking) {
        if ((int32_t)(now - brake_until) >= 0) {  // braked long enough: let go (coast) and stop
            stop();
            return true;
        }
        if (!brake_new) return false;
        brake_new = false;
        return true;  // apply the brake levels
    }
    if (now - last_us < kPeriodUs) return false;
    const float dt = (now - last_us) / 1e6f;
    last_us = now;

    if ((int32_t)(coast_until - now) > 0) {
        for (int i = 0; i < 4; i++) out[i] = 0;
        return true;
    }
    const bool settled = (int32_t)(now - start_us) > (int32_t)kSettleUs;

    float meas[4];
    for (int i = 0; i < 4; i++) {
        meas[i] = encoder::rpm_quick(i);
        if (meas[i] > 0 || targets[i] == 0) moving_us[i] = now;
    }

    // a wheel that never shows movement: its encoder isn't reading or the wheel is stuck,
    // so stop rather than keep pushing more power into it
    for (int i = 0; i < 4; i++) {
        if ((int32_t)(now - moving_us[i]) > (int32_t)kDeadUs) {
            fault_wheel = i;
            stop();
            return true;
        }
    }

    // FL check: compare its speed/target ratio with the middle of the other three
    float r[3];
    for (int i = 1; i < 4; i++) r[i - 1] = targets[i] != 0 ? meas[i] / std::fabs(targets[i]) : 0;
    const float others = r[0] + r[1] + r[2] - fmaxf(r[0], fmaxf(r[1], r[2])) - fminf(r[0], fminf(r[1], r[2]));

    float lvls[4] = {0, 0, 0, 0};
    for (int i = 0; i < 4; i++) {
        const float t = std::fabs(targets[i]);
        if (t == 0) {
            out[i] = brake_zero ? kBrake : 0;
            trim[i] = 0;
            continue;
        }
        // a reading faster than the motor can turn is noise (seen on FR 11/21: 420 rpm while stalled);
        // hold that wheel's power where it is instead of cutting it
        bool trust = meas[i] <= kMaxRealRpm;
        if (trust && i == encoder::FL && others > 0.3f) {
            trust = std::fabs(meas[i] / t - others) <= others * kSuspectPct / 100;
        }
        const float err = t - meas[i];
        float p = 0;
        if (settled && trust) {
            const float cap = heavy ? kTrimMaxHeavy : kTrimMax;
            trim[i] = clampf(trim[i] + kKi * err * dt, -cap, cap);
            p = kKp * err;
        }
        lvls[i] = clampf(feedforward(t) + trim[i] + p, 0, kFull);
    }

    // strafing only works with all four wheels pushing: one wheel that looks too fast (lifted, or a
    // bad reading) mustn't drop out while the others are straining
    if (heavy) {
        for (int i = 0; i < 4; i++) {
            if (targets[i] == 0) continue;
            float sum = 0;
            int n = 0;
            for (int j = 0; j < 4; j++) {
                if (j != i && targets[j] != 0) {
                    sum += lvls[j];
                    n++;
                }
            }
            if (n == 0) continue;
            const float floor_lvl = kHeavyFloor * sum / float(n);
            if (lvls[i] < floor_lvl) {
                lvls[i] = floor_lvl;
                trim[i] = clampf(floor_lvl - feedforward(std::fabs(targets[i])), -kTrimMaxHeavy, kTrimMaxHeavy);
            }
        }
    }

    for (int i = 0; i < 4; i++) {
        if (targets[i] != 0) out[i] = targets[i] < 0 ? -int(lvls[i]) : int(lvls[i]);
    }
    return true;
}

}  // namespace speed
