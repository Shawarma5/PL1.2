#include "washer.h"

#include <cstdio>

#include "expander.h"
#include "pico/stdlib.h"

namespace washer {
namespace {

constexpr uint8_t kBits[2] = {1 << 0, 1 << 1};  // GPB0 front, GPB1 back
constexpr const char* kNames[2] = {"front", "back"};

// wait after the leading inductive sensor sees metal before the color readings start; change with < and >.
// 11/21 test, driving forward: the washer was under the color sensor about 135-170 ms after the front
// sensor fired, i.e. for only one reading. So the readings start a little early and run past it,
// and one washer-colored reading is enough.
uint32_t delays[2] = {75, 75};
constexpr int kBurst = 8;              // color readings per washer, about 22 ms each, so ~180 ms covered
constexpr uint32_t kPollUs = 10000;    // read the inductive sensors every 10 ms
constexpr int kConfirm = 2;            // readings in a row before metal / clear counts
constexpr int kMaxQueue = 4;           // washers waiting for their color read

bool ready = false;
int dir = 0;
uint32_t last_poll = 0;
bool is_metal[2] = {false, false};
int streak[2] = {0, 0};

struct Pending {
    uint32_t seen_us;  // when the inductive sensor fired
    uint32_t at_us;    // when the color readings start
    int sensor;
    int dir;
};
Pending queue[kMaxQueue];
int queued = 0;
bool reading = false;
Pending current;
uint32_t count = 0;
color::Color last = color::Unsure;

// ms after the inductive sensor: when the readings started, and when each one finished
uint32_t start_ms = 0;
uint32_t end_ms[kBurst];
int stamped = 0;

// any washer color among the readings wins (the floor before and after the washer doesn't count
// against it); if two washer colors show up, the one seen more often, then the closer match
color::Color decide(int& votes_out) {
    int votes[5] = {0, 0, 0, 0, 0};
    float best[5] = {1e9f, 1e9f, 1e9f, 1e9f, 1e9f};
    for (int k = 0; k < color::burst_size(); k++) {
        const int c = color::burst_reading(k);
        votes[c]++;
        if (color::burst_off(k) < best[c]) best[c] = color::burst_off(k);
    }
    color::Color answer = color::Unsure;
    votes_out = 0;
    for (int c = color::Magenta; c <= color::Cyan; c++) {
        if (votes[c] > votes_out || (votes[c] > 0 && votes[c] == votes_out && best[c] < best[answer])) {
            votes_out = votes[c];
            answer = color::Color(c);
        }
    }
    if (votes_out == 0) {
        answer = votes[color::Floor] > 0 ? color::Floor : color::Unsure;
        votes_out = votes[answer];
    }
    return answer;
}

uint32_t reading_start(int k) { return k == 0 ? start_ms : end_ms[k - 1]; }

void report() {
    count++;
    int votes = 0;
    last = decide(votes);
    const int n = color::burst_size();
    const bool washer_color = last != color::Floor && last != color::Unsure;
    const char* sensor = kNames[current.sensor];
    const char* moving = current.dir > 0 ? "forward" : "backward";

    if (washer_color) {
        // when the washer was under the color sensor
        int first = -1, latest = -1;
        for (int k = 0; k < n; k++) {
            if (color::burst_reading(k) == last) {
                if (first < 0) first = k;
                latest = k;
            }
        }
        printf("washer #%lu: %s (%d of %d readings; %s sensor, moving %s), under the color sensor %lu-%lu ms after the %s sensor\n",
               (unsigned long)count, color::name(last), votes, n, sensor, moving,
               (unsigned long)reading_start(first), (unsigned long)end_ms[latest], sensor);
    } else {
        printf("washer #%lu: no washer color seen (%s sensor, moving %s) - readings covered %lu-%lu ms after the %s sensor\n",
               (unsigned long)count, sensor, moving, (unsigned long)start_ms, (unsigned long)end_ms[n - 1], sensor);
    }
    printf("  readings:");
    for (int k = 0; k < n; k++) {
        printf("%s %lu-%lu ms %s %.1f", k ? " |" : "", (unsigned long)reading_start(k), (unsigned long)end_ms[k],
               color::name(color::burst_reading(k)), (double)color::burst_off(k));
    }
    printf("\n");
    if (!washer_color) {
        printf("  the washer was outside that window: change where it starts with < and >\n");
    } else if (color::burst_reading(0) == last) {
        printf("  the washer was already there at the first reading: if this keeps happening, shorten the delay with <\n");
    } else if (color::burst_reading(n - 1) == last) {
        printf("  the washer was still there at the last reading: if this keeps happening, lengthen the delay with >\n");
    }
}

void detected(int s, uint32_t now) {
    const int leading = dir > 0 ? FRONT : (dir < 0 ? BACK : -1);
    if (leading < 0) {
        printf("washer: metal under the %s sensor (not driving straight, no color read)\n", kNames[s]);
        return;
    }
    if (s != leading) return;  // the trailing sensor sees the same washer later
    if (!color::on()) {
        printf("washer: metal under the %s sensor (color sensor off)\n", kNames[s]);
        return;
    }
    if (queued == kMaxQueue) {
        printf("washer: too many washers at once, skipped one\n");
        return;
    }
    queue[queued++] = {now, now + delays[s] * 1000, s, dir};
    printf("washer: metal under the %s sensor, color readings start in %lu ms\n", kNames[s], (unsigned long)delays[s]);
}

void poll(uint32_t now) {
    const int port = expander::read(expander::GPIOB);
    if (port < 0) return;
    for (int s = 0; s < 2; s++) {
        const bool m = !(port & kBits[s]);
        if (m == is_metal[s]) {
            streak[s] = 0;
        } else if (++streak[s] >= kConfirm) {
            is_metal[s] = m;
            streak[s] = 0;
            if (m) detected(s, now);
        }
    }
}

}  // namespace

void init() {
    if (!expander::init()) {
        printf("washer: expander not found, inductive sensors off\n");
        return;
    }
    const int pu = expander::read(expander::GPPUB);
    const int io = expander::read(expander::IODIRB);
    if (pu < 0 || io < 0) return;
    expander::write(expander::IODIRB, uint8_t(io) | kBits[0] | kBits[1]);  // inputs
    expander::write(expander::GPPUB, uint8_t(pu) | kBits[0] | kBits[1]);   // pull-ups for the optocoupler
    ready = true;
}

void update() {
    if (!ready) return;
    const uint32_t now = time_us_32();
    if (now - last_poll >= kPollUs) {
        last_poll = now;
        poll(now);
    }

    // start the next color read when its washer should be under the sensor
    if (!reading && queued > 0 && (int32_t)(now - queue[0].at_us) >= 0 && !color::burst_busy()) {
        current = queue[0];
        for (int k = 1; k < queued; k++) queue[k - 1] = queue[k];
        queued--;
        color::burst_clear();
        color::start_burst(kBurst);
        reading = true;
        start_ms = (now - current.seen_us) / 1000;
        stamped = 0;
    }
    if (reading) {
        // note when each reading finishes (the loop runs much faster than one reading)
        while (stamped < color::burst_size() && stamped < kBurst) end_ms[stamped++] = (now - current.seen_us) / 1000;
        if (color::burst_ready()) {
            reading = false;
            report();
            color::burst_clear();
        }
    }
}

void set_direction(int d) {
    if (d != dir) queued = 0;  // pending reads were timed for the old direction
    dir = d;
}

int direction() { return dir; }

// changes the delay for the way the rover is driving (forward = front sensor, backward = back sensor),
// or both when it isn't driving straight: the color sensor may not be the same distance from each sensor
void change_delay(int delta) {
    for (int s = 0; s < 2; s++) {
        if (dir > 0 && s != FRONT) continue;
        if (dir < 0 && s != BACK) continue;
        int v = int(delays[s]) + delta;
        delays[s] = v < 0 ? 0 : uint32_t(v);
    }
    printf("washer: color delay front %lu ms, back %lu ms%s - to keep them, set delays[] in washer.cpp\n",
           (unsigned long)delays[FRONT], (unsigned long)delays[BACK],
           dir > 0 ? " (changed front: driving forward)" : (dir < 0 ? " (changed back: driving backward)" : ""));
}

uint32_t delay_ms(int s) { return delays[s]; }
bool metal(int s) { return is_metal[s]; }
uint32_t found() { return count; }
color::Color last_color() { return last; }

}  // namespace washer
