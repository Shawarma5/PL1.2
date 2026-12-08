#include "nav.h"

#include <cstdio>

#include "arm.h"
#include "encoder.hpp"
#include "pico/stdlib.h"
#include "speed.h"
#include "tape.h"
#include "ultra.h"
#include "washer.h"

namespace nav {
namespace {

// ================================ the one setting to change ================================
constexpr color::Color kTeamColor = color::Magenta;  // color::Magenta, color::Yellow or color::Cyan
// ===========================================================================================

// speeds in wheel rpm (speed matching holds the wheels at these)
constexpr float kPassRpm = 120;   // driving a lane (the washer color delay was tuned around this speed)
constexpr float kSeekRpm = 80;    // finding the edge, stepping on and off the tape, shifting lanes
constexpr float kSquareRpm = 80;  // creeping straight onto the tape when squaring up
constexpr float kPivotRpm = 60;   // pivoting about a corner (alignment, squaring up): the fastest wheel turns at twice this

// distances in wheel turns (1 turn = 8 encoder changes = one wheel circumference)
constexpr float kStartTurns = 0.5f;       // nudge forward, away from the bucket
constexpr float kFindEdgeMaxTurns = 8;    // strafing this far without BR finding tape = stop
constexpr float kStepOffTurns = 0.25f;    // step off the tape before squaring up onto it again, slowly
constexpr float kEdgeWindowTurns = 0.2f;  // a lane's far edge = both leading sensors on tape within this much of each other
constexpr float kSideStepTurns = 0.25f;   // one leading sensor alone on tape = a side edge: strafe this far away from it
constexpr float kBackoffTurns = 0.3f;     // back off the tape after a lane end, before shifting over
constexpr float kLaneTurns = 1.0f;        // sideways shift between lanes (strafing slips, so the rover moves less than this)
constexpr float kPassMaxTurns = 20;       // a lane this long without tape = something's in the way: end the lane there
constexpr float kPickupTurnsFwd = 1.5f;   // driving forward: front inductive sensor fires -> washer under the magnet (arm at the back)
constexpr float kPickupTurnsBack = 1.5f;  // driving backward: back inductive sensor fires -> washer under the magnet (arm at the front)

// times
constexpr uint32_t kPivotMaxMs = 4000;       // the start pivot (about 45 degrees) gives up after this
constexpr uint32_t kSquareMaxMs = 2500;      // squaring up gives up (and carries on) after this
constexpr uint32_t kSquarePivotMaxMs = 600;  // ...and the pivot part of it after this (only a few degrees are expected)
constexpr uint32_t kStepMaxMs = 3000;        // a short step that hasn't finished by now carries on anyway
constexpr uint32_t kLaneMaxMs = 6000;        // a lane shift carries on after this even if it hasn't gone far enough
constexpr uint32_t kSettleMs = 200;          // stopped this long before the arm moves or the rover sets off again

// Stops brake (both H-bridge inputs high, which the bridge design treats as brake) so the rover stops
// where the sensors said, instead of coasting on. Set to false to coast to a stop instead.
constexpr bool kUseBrake = true;
constexpr uint32_t kBrakeMs = 120;

// ultrasonic (assumed to face forward): end a forward lane early when something is this close.
// Off until the sensor has been tested.
constexpr bool kUseUltrasonic = false;
constexpr float kObstacleCm = 15;

// ---- functionality test (F): pick up one washer of a typed color and deposit it in the bucket ahead ----
constexpr float kFtRpm = 120;                // driving toward the washer (the color delay was tuned around this speed)
constexpr uint32_t kFtPickupDelayMs = 500;   // after the right color is read: keep driving this long (washer gets to the magnet), then stop and grab
constexpr float kFtArmClearCm = 10;          // the arm hangs ~5 cm past the front at floor level: room needed to swing it there
constexpr float kFtBucketStopCm = 8;         // while looking for the washer, never get closer to the bucket than this
constexpr float kFtDepositCm = 3.5f;         // creep up until the reading is this close, then tip the bin. It pings every 60 ms
                                             // and brakes after, so it ends up about 1-2 cm closer (and it can't read under ~2 cm)
constexpr float kFtApproachRpm = 80;         // creeping toward the bucket, and backing away from it
constexpr float kFtSearchMaxTurns = 12;      // no washer of that color in this far: stop
constexpr float kFtApproachMaxTurns = 4;     // safety limit on the final creep
constexpr float kFtBackupMaxTurns = 3;       // safety limit on backing away to make room for the arm
constexpr uint32_t kFtNoEchoMs = 1000;       // no ultrasonic reading this long when one is needed: stop
constexpr uint32_t kFtDumpHoldMs = 1500;     // bin held tipped this long

enum class Phase { Idle, Prep, Start, FindEdge, Align, Step, Square, WaitArm, Pass, Backoff, Lane, Pickup, Rearm,
                   FtPrep, FtSearch, FtDelay, FtGrab, FtClear, FtLift, FtStow, FtApproach, FtDeposit };
const char* const kPhaseNames[] = {"idle",           "arm to the back",      "nudging forward", "strafing to the edge",
                                   "aligning",       "stepping",             "squaring up",     "arm to the trailing side",
                                   "driving a lane", "backing off the tape", "shifting lanes",  "picking up",
                                   "arm back to the trailing side",
                                   "functionality test: arm to the back", "functionality test: looking for the washer",
                                   "functionality test: washer on its way to the magnet", "functionality test: grabbing",
                                   "functionality test: making room for the arm", "functionality test: into the bin",
                                   "functionality test: arm out of the way", "functionality test: creeping up to the bucket",
                                   "functionality test: tipping the bin"};
const char* const kTapeNames[] = {"BL", "BR", "FL", "FR"};  // tape:: order

Phase phase = Phase::Idle;
bool align_only = false;
uint32_t phase_at = 0;   // when the current phase started (ms)
uint32_t run_start = 0;
uint32_t mark[4];        // encoder counts when the current phase (or its move) started
uint32_t lane_mark[4];   // encoder counts when the current lane started (kept through pickups and side steps)
bool started = false;    // the current phase's move has begun (phases that wait for a stop first)

int dir = 1;  // lane direction: +1 forward, -1 backward
int lanes = 0;
int arm_tries = 0;
bool arm_started = false;

// a short move, then something else
enum class Then { SquareStart, SquareEdge, ResumeLane };
float step_rpm[4];
bool step_boost = false;
float step_turns = 0;
Then step_then = Then::ResumeLane;

// squaring up: the pair of sensors at the end moving toward the tape (+1 front pair, -1 back pair)
int sq_dir = 1;
bool sq_start = false;  // part of the start alignment (then the first lane), rather than a lane end
enum class Sq { Approach, Stopping, Pivot };  // straight on until one sensor is on the tape, stop, pivot about it
Sq sq_step = Sq::Approach;
int sq_sign = 1;  // -1 after sliding past the tape while stopping: come back to it
uint32_t pivot_at = 0;
bool hit_left = false, hit_right = false;

// lane edge check
int edge_first = -1;  // tape:: sensor of the leading pair that touched tape first, -1 = none yet
float edge_at = 0;

// functionality test
color::Color ft_color = color::Magenta;
uint32_t ft_read_at = 0;   // when the right color was read
uint32_t echo_lost_at = 0; // since when there's been no fresh ultrasonic reading (0 = there is one)
int bin_step = 0;          // deposit: 0 tip, 1 tipping, 2 holding, 3 returning
uint32_t bin_at = 0;

// washers
bool lead_metal = false;
float detect_at = 0;      // lane distance where the leading inductive sensor last fired
uint32_t found_seen = 0;  // washer::found() already handled
bool pickup_pending = false;
float pickup_at = 0;
int seen = 0, picked = 0, skipped = 0;

// motors (all moves go through speed matching)
float cur[4] = {0, 0, 0, 0};
bool cur_boost = false;
bool cur_hold = false;
bool moving = false;
uint32_t halted_at = 0;

uint32_t now_ms() { return to_ms_since_boot(get_absolute_time()); }

void set_mark(uint32_t m[4]) {
    for (int i = 0; i < 4; i++) m[i] = encoder::edges(i);
}

// distance since a mark: the middle two of the four wheels, so one bad encoder can't throw it off
float turns_since(const uint32_t m[4]) {
    float d[4];
    for (int i = 0; i < 4; i++) d[i] = float(encoder::edges(i) - m[i]) / encoder::kEdgesPerTurn;
    for (int i = 1; i < 4; i++) {
        const float v = d[i];
        int j = i - 1;
        while (j >= 0 && d[j] > v) {
            d[j + 1] = d[j];
            j--;
        }
        d[j + 1] = v;
    }
    return (d[1] + d[2]) / 2;
}

// hold = wheels given 0 brake (stay put) instead of coasting
void go(float fl, float fr, float bl, float br, bool boost, bool hold = false) {
    if (moving && boost == cur_boost && hold == cur_hold && fl == cur[0] && fr == cur[1] && bl == cur[2] && br == cur[3]) return;
    const float t[4] = {fl, fr, bl, br};
    for (int i = 0; i < 4; i++) cur[i] = t[i];
    cur_boost = boost;
    cur_hold = hold;
    moving = true;
    speed::set_targets(t, boost, hold);
}

// rover.cpp turns the motors off when speed matching stops
void halt() {
    if (kUseBrake) speed::brake(kBrakeMs);
    else if (speed::active()) speed::stop();
    moving = false;
    halted_at = now_ms();
}

bool settled() { return !moving && now_ms() - halted_at >= kSettleMs; }

void forward(float rpm) { go(rpm, rpm, rpm, rpm, false); }        // negative = backward
void strafe_right(float rpm) { go(rpm, -rpm, -rpm, rpm, true); }  // negative = left

// Pivots about one corner: that corner's wheel holds still while the rover turns and slides around it
// (mecanum inverse kinematics for a square wheel layout). Each swings the other sensor of the same end
// toward the tape: it's the start alignment, and how the rover squares up once one sensor of a pair is
// on the tape. Wheel speeds FL FR BL BR, times the pivot rpm (negative = the other way round).
const float kPivotFL[4] = {0, 1, -1, 2};   // driving forward, FL on the tape: turn left about FL, FR comes forward
const float kPivotFR[4] = {1, 0, 2, -1};   // driving forward, FR on the tape: turn right about FR, FL comes forward
const float kPivotBL[4] = {1, -2, 0, -1};  // driving backward, BL on the tape: turn right about BL, BR comes back
const float kPivotBR[4] = {-2, 1, -1, 0};  // driving backward, BR on the tape: turn left about BR, BL comes back

void pivot(const float p[4], float rpm) { go(p[0] * rpm, p[1] * rpm, p[2] * rpm, p[3] * rpm, true, kUseBrake); }

void enter(Phase p) {
    phase = p;
    phase_at = now_ms();
    started = false;
    set_mark(mark);
}

uint32_t phase_ms() { return now_ms() - phase_at; }

arm::Side trailing(int d) { return d > 0 ? arm::Side::Back : arm::Side::Front; }
int lead_left(int d) { return d > 0 ? tape::FL : tape::BL; }
int lead_right(int d) { return d > 0 ? tape::FR : tape::BR; }

bool ft_mode = false;

void wrap_up() {
    const unsigned long secs = (now_ms() - run_start) / 1000;
    if (ft_mode) printf("run: %d washer(s) picked up, %lu s\n", picked, secs);
    else printf("run: %d lane(s), %d washer(s) seen, %d picked up, %d skipped, %lu s\n", lanes, seen, picked, skipped, secs);
}

void end_run(const char* how, const char* why) {
    halt();
    washer::set_direction(0);
    phase = Phase::Idle;
    printf("run: %s - %s\n", how, why);
    wrap_up();
}

void fail(const char* why) { end_run("stopped", why); }
void finish(const char* why) { end_run("finished", why); }

// stop, then (once still) make a short move, then do what's next
void start_step(float fl, float fr, float bl, float br, bool boost, float turns, Then then) {
    halt();
    step_rpm[0] = fl;
    step_rpm[1] = fr;
    step_rpm[2] = bl;
    step_rpm[3] = br;
    step_boost = boost;
    step_turns = turns;
    step_then = then;
    enter(Phase::Step);
}

// carry on driving the current lane (at the start, after a pickup, or after a side step)
void resume_lane() {
    enter(Phase::Pass);
    lead_metal = washer::metal(dir > 0 ? washer::FRONT : washer::BACK);
    found_seen = washer::found();
    edge_first = -1;
    washer::set_direction(dir);
    forward(dir * kPassRpm);
}

void start_lane() {
    lanes++;
    set_mark(lane_mark);
    pickup_pending = false;
    printf("run: lane %d, driving %s (arm at the %s, %s inductive sensor leading)\n", lanes,
           dir > 0 ? "forward" : "backward", arm::side_name(), dir > 0 ? "front" : "back");
    resume_lane();
}

// stop, then (once still) back off the tape and shift over a lane
void start_backoff() {
    halt();
    enter(Phase::Backoff);
    // swap the arm to the next lane's trailing side while backing off and shifting over
    arm_tries = 0;
    if (!arm::busy() && arm::side() != trailing(-dir)) arm::to_other_side();
}

void aligned() {
    halt();
    if (align_only) {
        finish("start + align done");
        return;
    }
    dir = 1;
    arm_tries = 0;
    enter(Phase::WaitArm);
}

void end_square(const char* how) {
    printf("run: %s\n", how);
    if (sq_start) aligned();
    else start_backoff();
}

// d = which end's pair squares up (+1 front, -1 back). Starts from a stop.
void start_square(int d, bool for_start) {
    halt();
    sq_dir = d;
    sq_start = for_start;
    sq_step = Sq::Approach;
    sq_sign = 1;
    hit_left = hit_right = false;
    enter(Phase::Square);
}

void update_square() {
    if (!started) {  // wait until the rover is still
        if (!settled()) return;
        started = true;
        phase_at = now_ms();
    }
    const int left = lead_left(sq_dir), right = lead_right(sq_dir);
    // single readings here: the confirmed reading lags a loop or two, which is a few mm of travel
    const bool on_l = tape::on_tape_now(left), on_r = tape::on_tape_now(right);
    const bool pivot_too_long = sq_step == Sq::Pivot && now_ms() - pivot_at > kSquarePivotMaxMs;
    if (phase_ms() > kSquareMaxMs || pivot_too_long) {
        if (hit_left || hit_right) printf("run: %s didn't reach the tape\n", kTapeNames[hit_left ? right : left]);
        else printf("run: neither %s nor %s found the tape\n", kTapeNames[left], kTapeNames[right]);
        end_square("carrying on without squaring up");
        return;
    }
    switch (sq_step) {
        case Sq::Approach:  // straight on toward the tape
            if (on_l || on_r) {
                halt();  // stop before pivoting: reversing wheels mid-move would coast and overshoot
                sq_step = Sq::Stopping;
                return;
            }
            forward(sq_dir * sq_sign * kSquareRpm);
            return;
        case Sq::Stopping:
            if (!settled()) return;
            if (on_l && on_r) {
                end_square("squared up on the tape");
                return;
            }
            hit_left = on_l;
            hit_right = on_r;
            if (!on_l && !on_r) {  // slid past the tape while stopping: go back to it
                sq_sign = -sq_sign;
                printf("run: slid past the tape - coming back to it\n");
                sq_step = Sq::Approach;
                return;
            }
            sq_step = Sq::Pivot;
            pivot_at = now_ms();
            break;
        case Sq::Pivot:
            if ((hit_left && on_r) || (hit_right && on_l)) {
                end_square("squared up on the tape");
                return;
            }
            break;
    }
    // pivot about the corner that's on the tape until the other sensor of the pair gets there
    // (the other way round when coming back from beyond the tape)
    if (hit_left) pivot(sq_dir > 0 ? kPivotFL : kPivotBL, sq_sign * kPivotRpm);
    else pivot(sq_dir > 0 ? kPivotFR : kPivotBR, sq_sign * kPivotRpm);
}

void update_step() {
    if (!started) {
        if (!settled()) return;
        started = true;
        phase_at = now_ms();
        set_mark(mark);
        go(step_rpm[0], step_rpm[1], step_rpm[2], step_rpm[3], step_boost);
        return;
    }
    if (turns_since(mark) < step_turns && phase_ms() < kStepMaxMs) return;
    switch (step_then) {
        case Then::SquareStart: start_square(-1, true); break;
        case Then::SquareEdge: start_square(dir, false); break;
        case Then::ResumeLane:
            halt();
            arm_tries = 0;
            enter(Phase::Rearm);  // the arm is already on the trailing side, so this just waits for the stop
            break;
    }
}

void update_pass() {
    const float d = turns_since(lane_mark);

    // washers: remember where the leading inductive sensor fired; the color answer comes a little later
    const bool m = washer::metal(dir > 0 ? washer::FRONT : washer::BACK);
    if (m && !lead_metal) detect_at = d;
    lead_metal = m;
    if (washer::found() != found_seen) {
        found_seen = washer::found();
        const color::Color c = washer::last_color();
        if (c == color::Floor || c == color::Unsure) {
            printf("run: metal at %.2f turns but no washer color (tape, or the read missed it)\n", (double)detect_at);
        } else if (c != kTeamColor) {
            seen++;
            printf("run: %s washer at %.2f turns - not ours, leaving it\n", color::name(c), (double)detect_at);
        } else if (pickup_pending) {
            seen++;
            skipped++;
            printf("run: another %s washer while one is waiting for the magnet - skipping it\n", color::name(c));
        } else {
            seen++;
            pickup_pending = true;
            pickup_at = detect_at + (dir > 0 ? kPickupTurnsFwd : kPickupTurnsBack);
            printf("run: %s washer at %.2f turns - ours, stopping at %.2f turns to pick it up\n", color::name(c),
                   (double)detect_at, (double)pickup_at);
        }
    }

    // tape ahead: the far edge if both leading sensors get there close together; one on its own is a
    // side edge the rover has drifted onto (or a stray reading)
    const int left = lead_left(dir), right = lead_right(dir);
    const bool on_l = tape::on_tape(left), on_r = tape::on_tape(right);
    if (edge_first < 0 && (on_l || on_r)) {
        edge_first = on_l ? left : right;
        edge_at = d;
        forward(dir * kSquareRpm);  // slow down while checking
    }
    if (edge_first >= 0) {
        const bool other_on = edge_first == left ? on_r : on_l;
        if (other_on) {
            if (pickup_pending) {
                pickup_pending = false;
                skipped++;
                printf("run: reached the edge before the washer got to the magnet - skipped it\n");
            }
            printf("run: lane %d reached the edge after %.2f turns - stepping back, then squaring up on it\n", lanes,
                   (double)d);
            washer::set_direction(0);
            const float s = -dir * kSeekRpm;
            start_step(s, s, s, s, false, kStepOffTurns, Then::SquareEdge);
            return;
        }
        if (d - edge_at > kEdgeWindowTurns) {
            const bool right_side = edge_first == right;
            printf("run: only %s found tape - a side edge? strafing %s, away from it\n", kTapeNames[edge_first],
                   right_side ? "left" : "right");
            washer::set_direction(0);
            const float s = right_side ? -kSeekRpm : kSeekRpm;
            start_step(s, -s, -s, s, true, kSideStepTurns, Then::ResumeLane);
            return;
        }
    }

    // team-color washer under the magnet
    if (pickup_pending && d >= pickup_at) {
        washer::set_direction(0);
        halt();
        pickup_pending = false;
        arm_started = false;
        printf("run: stopping for the pickup at %.2f turns\n", (double)d);
        enter(Phase::Pickup);
        return;
    }

    // no tape (bucket, other rover...)
    const bool blocked = kUseUltrasonic && dir > 0 && ultra::fresh() && ultra::distance_cm() < kObstacleCm;
    if (blocked || d > kPassMaxTurns) {
        if (blocked) {
            printf("run: something %.0f cm ahead - ending lane %d here\n", (double)ultra::distance_cm(), lanes);
        } else {
            printf("run: no tape after %.1f turns - something's in the way, ending lane %d here\n", (double)d, lanes);
        }
        if (pickup_pending) {
            pickup_pending = false;
            skipped++;
        }
        washer::set_direction(0);
        start_backoff();
    }
}

// ---- functionality test ----

// true when there's a fresh ultrasonic reading; stops the test if there hasn't been one for too long
bool echo_ok(const char* need) {
    if (ultra::fresh()) {
        echo_lost_at = 0;
        return true;
    }
    if (echo_lost_at == 0) echo_lost_at = now_ms();
    if (now_ms() - echo_lost_at > kFtNoEchoMs) {
        char msg[96];
        snprintf(msg, sizeof msg, "no ultrasonic reading - can't %s (check it with u)", need);
        fail(msg);
    }
    return false;
}

void update_ft() {
    switch (phase) {
        case Phase::FtPrep:  // driving forward, so the arm trails at the back
            if (arm::busy()) break;
            if (arm::side() == arm::Side::Back) {
                printf("run: driving forward, looking for a %s washer\n", color::name(ft_color));
                enter(Phase::FtSearch);
                set_mark(lane_mark);
                lead_metal = washer::metal(washer::FRONT);
                found_seen = washer::found();
                washer::set_direction(1);
                forward(kFtRpm);
            } else if (arm::side() == arm::Side::Unknown) {
                fail("the arm's position is unknown - put it at the back by hand, press k, then start again");
            } else if (++arm_tries > 3) {
                fail("the arm didn't get to the back");
            } else {
                printf("run: moving the arm to the back first\n");
                arm::to_other_side();
            }
            break;

        case Phase::FtSearch:
        case Phase::FtDelay: {
            const float d = turns_since(lane_mark);
            if (phase == Phase::FtSearch && washer::found() != found_seen) {
                found_seen = washer::found();
                const color::Color c = washer::last_color();
                if (c == ft_color) {
                    printf("run: %s washer read at %.2f turns - grabbing it in %lu ms\n", color::name(c), (double)d,
                           (unsigned long)kFtPickupDelayMs);
                    ft_read_at = now_ms();
                    enter(Phase::FtDelay);
                } else if (c == color::Floor || c == color::Unsure) {
                    printf("run: metal but no washer color - carrying on\n");
                } else {
                    printf("run: %s washer - not the one, carrying on\n", color::name(c));
                }
            }
            const bool close = ultra::fresh() && ultra::distance_cm() <= kFtBucketStopCm;
            if (phase == Phase::FtDelay && (now_ms() - ft_read_at >= kFtPickupDelayMs || close)) {
                if (close) printf("run: bucket %.0f cm ahead - grabbing now\n", (double)ultra::distance_cm());
                washer::set_direction(0);
                halt();
                arm::magnet(true);
                enter(Phase::FtGrab);
                break;
            }
            if (phase == Phase::FtSearch && close) {
                char msg[80];
                snprintf(msg, sizeof msg, "got to the bucket without seeing a %s washer", color::name(ft_color));
                fail(msg);
            } else if (phase == Phase::FtSearch && d > kFtSearchMaxTurns) {
                char msg[80];
                snprintf(msg, sizeof msg, "no %s washer within %.0f turns", color::name(ft_color), (double)kFtSearchMaxTurns);
                fail(msg);
            }
            break;
        }

        case Phase::FtGrab:  // stopped with the magnet on, so the washer sticks while we check for room
            if (!settled()) break;
            echo_lost_at = 0;
            enter(Phase::FtClear);
            break;

        case Phase::FtClear:  // the arm swings over to the front, where it hangs past the bumper: back up if the bucket's too close
            if (!started) {
                if (!settled() || !echo_ok("check there's room to swing the arm")) break;
                const float cm = ultra::distance_cm();
                if (cm >= kFtArmClearCm) {
                    printf("run: bucket %.0f cm ahead - room for the arm, lifting the washer into the bin\n", (double)cm);
                    arm::pickup_and_drop();
                    if (!arm::busy()) {
                        fail("the arm couldn't start the pickup");
                        break;
                    }
                    enter(Phase::FtLift);
                    break;
                }
                printf("run: bucket only %.0f cm ahead - backing up to %.0f cm before swinging the arm\n", (double)cm,
                       (double)kFtArmClearCm);
                started = true;
                set_mark(mark);
                forward(-kFtApproachRpm);
                break;
            }
            if (turns_since(mark) > kFtBackupMaxTurns) {
                fail("backed up the limit and the bucket still reads too close");
                break;
            }
            if (!echo_ok("check there's room to swing the arm")) break;
            if (ultra::distance_cm() >= kFtArmClearCm + 1) {
                halt();
                started = false;  // stop, then check again and lift
            }
            break;

        case Phase::FtLift:  // arm: back -> front -> drop, magnet off, falls to the front
            if (arm::busy()) break;
            printf("run: washer dropped in the bin - arm to the back, out of the way\n");
            picked++;
            arm_tries = 0;
            arm::to_other_side();
            enter(Phase::FtStow);
            break;

        case Phase::FtStow:
            if (arm::busy()) break;
            if (arm::side() != arm::Side::Back) {
                if (arm::side() == arm::Side::Unknown || ++arm_tries > 3) {
                    fail("the arm didn't get to the back");
                    break;
                }
                arm::to_other_side();
                break;
            }
            if (!settled()) break;
            printf("run: creeping up to the bucket\n");
            echo_lost_at = 0;
            enter(Phase::FtApproach);
            forward(kFtApproachRpm);
            break;

        case Phase::FtApproach:
            if (turns_since(mark) > kFtApproachMaxTurns) {
                fail("crept the limit without the bucket reading close - not depositing");
                break;
            }
            if (!echo_ok("see the bucket")) break;
            if (ultra::distance_cm() <= kFtDepositCm) {
                halt();
                printf("run: bucket %.1f cm ahead - tipping the bin\n", (double)ultra::distance_cm());
                bin_step = 0;
                enter(Phase::FtDeposit);
            }
            break;

        case Phase::FtDeposit:
            if (bin_step == 0) {
                if (!settled()) break;
                arm::bin_dump();
                bin_step = 1;
            } else if (bin_step == 1) {
                if (arm::bin_busy()) break;
                bin_at = now_ms();
                bin_step = 2;
            } else if (bin_step == 2) {
                if (now_ms() - bin_at < kFtDumpHoldMs) break;
                arm::bin_return();
                bin_step = 3;
            } else if (!arm::bin_busy()) {
                finish("functionality test done - washer deposited");
            }
            break;

        default:
            break;
    }
}

void begin(bool only_align) {
    if (phase != Phase::Idle) {
        printf("run: already running\n");
        return;
    }
    align_only = only_align;
    ft_mode = false;
    dir = 1;
    lanes = 0;
    seen = picked = skipped = 0;
    arm_tries = 0;
    moving = false;
    run_start = now_ms();
    washer::set_direction(0);
    printf("run: %s, team color %s - any key stops it\n", only_align ? "start + align only" : "full run",
           color::name(kTeamColor));
    for (int s = 0; s < tape::kCount; s++) {
        if (tape::on_tape(s)) printf("run: note - %s already reads tape\n", kTapeNames[s]);
    }
    enter(Phase::Prep);
}

void begin_ft(color::Color c) {
    if (phase != Phase::Idle) {
        printf("run: already running\n");
        return;
    }
    ft_mode = true;
    ft_color = c;
    dir = 1;
    lanes = 0;
    seen = picked = skipped = 0;
    arm_tries = 0;
    moving = false;
    run_start = now_ms();
    washer::set_direction(0);
    printf("run: functionality test - pick up a %s washer, deposit it in the bucket ahead. Any key stops it\n",
           color::name(c));
    if (!ultra::on()) printf("run: note - the ultrasonic sensor is off (expander not found); the test will stop when it needs it\n");
    else if (ultra::fresh()) printf("run: bucket reads %.0f cm ahead\n", (double)ultra::distance_cm());
    enter(Phase::FtPrep);
}

}  // namespace

void init() { phase = Phase::Idle; }

void update() {
    if (phase == Phase::Idle) return;
    if (moving && !speed::active()) {  // speed matching stopped itself (wheel stuck) or was stopped elsewhere
        moving = false;
        fail("speed matching stopped (see the message above)");
        return;
    }

    if (phase >= Phase::FtPrep) {
        update_ft();
        return;
    }

    switch (phase) {
        case Phase::Prep:  // the first lane is forward, so the arm starts at the back
            if (arm::busy()) break;
            if (arm::side() == arm::Side::Back) {
                printf("run: nudging forward\n");
                enter(Phase::Start);
                forward(kPassRpm);
            } else if (arm::side() == arm::Side::Unknown) {
                fail("the arm's position is unknown - put it at the back by hand, press k, then start again");
            } else if (++arm_tries > 3) {
                fail("the arm didn't get to the back");
            } else {
                printf("run: moving the arm to the back first\n");
                arm::to_other_side();
            }
            break;

        case Phase::Start:
            if (turns_since(mark) >= kStartTurns) {
                printf("run: strafing right until BR finds the edge\n");
                enter(Phase::FindEdge);
                strafe_right(kSeekRpm);
            }
            break;

        case Phase::FindEdge:
            if (tape::on_tape(tape::BR)) {
                printf("run: BR on tape after %.2f turns - pivoting left around it until BL finds the tape\n",
                       (double)turns_since(mark));
                halt();
                enter(Phase::Align);
            } else if (tape::on_tape(tape::FR) || tape::on_tape(tape::FL) || tape::on_tape(tape::BL)) {
                fail(tape::on_tape(tape::FR)   ? "FR found tape before BR"
                     : tape::on_tape(tape::FL) ? "FL found tape before BR"
                                               : "BL found tape before BR");
            } else if (turns_since(mark) > kFindEdgeMaxTurns) {
                fail("strafed the limit without BR finding tape");
            }
            break;

        case Phase::Align:  // the big turn (about 45 degrees) onto the edge
            if (!started) {
                if (!settled()) break;
                started = true;
                phase_at = now_ms();
                pivot(kPivotBR, kPivotRpm);
                break;
            }
            if (tape::on_tape_now(tape::BL)) {
                printf("run: BL on tape too - stepping forward, then squaring up backward onto the edge\n");
                start_step(kSeekRpm, kSeekRpm, kSeekRpm, kSeekRpm, false, kStepOffTurns, Then::SquareStart);
            } else if (phase_ms() > kPivotMaxMs) {
                fail("BL never reached the tape while pivoting");
            }
            break;

        case Phase::Step:
            update_step();
            break;

        case Phase::Square:
            update_square();
            break;

        case Phase::WaitArm:  // stopped: get the arm to the trailing side, then start the next lane
            if (!settled() || arm::busy()) break;
            if (arm::side() != trailing(dir)) {
                if (arm::side() == arm::Side::Unknown || ++arm_tries > 3) {
                    fail("the arm didn't get to the trailing side");
                    break;
                }
                arm::to_other_side();
                break;
            }
            start_lane();
            break;

        case Phase::Pass:
            update_pass();
            break;

        case Phase::Backoff:
            if (!started) {
                if (!settled()) break;
                started = true;
                set_mark(mark);
                forward(-dir * kSeekRpm);
                break;
            }
            if (turns_since(mark) >= kBackoffTurns) {
                printf("run: shifting right one lane\n");
                enter(Phase::Lane);
                strafe_right(kSeekRpm);
            }
            break;

        case Phase::Lane: {
            // the right-hand sensor at the end away from the edge we just left finds the field's right edge
            const int far_right = dir > 0 ? tape::BR : tape::FR;
            if (tape::on_tape(far_right)) {
                finish("reached the right edge of the field");
                break;
            }
            if (turns_since(mark) >= kLaneTurns || phase_ms() > kLaneMaxMs) {
                halt();
                dir = -dir;
                arm_tries = 0;
                enter(Phase::WaitArm);
            }
            break;
        }

        case Phase::Pickup:
            if (!arm_started) {
                if (!settled() || arm::busy()) break;
                arm::pickup_and_drop();
                arm_started = true;
                if (!arm::busy()) {
                    printf("run: the arm couldn't start the pickup - carrying on\n");
                    arm_tries = 0;
                    enter(Phase::Rearm);
                }
                break;
            }
            if (arm::busy()) break;
            picked++;
            printf("run: washer dropped in the bin (%d so far)\n", picked);
            arm_tries = 0;
            enter(Phase::Rearm);
            break;

        case Phase::Rearm:  // stopped mid-lane: arm back to the trailing side if needed, then carry on with the lane
            if (arm::busy()) break;
            if (arm::side() != trailing(dir)) {
                if (arm::side() == arm::Side::Unknown || ++arm_tries > 3) {
                    fail("the arm didn't get back to the trailing side");
                    break;
                }
                arm::to_other_side();
                break;
            }
            if (!settled()) break;
            printf("run: carrying on with lane %d\n", lanes);
            resume_lane();
            break;

        default:
            break;
    }
}

void start_full() { begin(false); }
void start_align_only() { begin(true); }
void start_functionality(color::Color c) { begin_ft(c); }

void stop(const char* why) {
    if (phase != Phase::Idle) fail(why);
}

bool running() { return phase != Phase::Idle; }
color::Color team() { return kTeamColor; }

void print_status() {
    printf("run: %s", kPhaseNames[int(phase)]);
    if (ft_mode && phase != Phase::Idle) {
        printf(" (%s washer)\n", color::name(ft_color));
        return;
    }
    if (phase != Phase::Idle) {
        printf(", lane %d %s, %d seen, %d picked up", lanes, dir > 0 ? "forward" : "backward", seen, picked);
    }
    printf(" (team color %s)\n", color::name(kTeamColor));
}

}  // namespace nav
