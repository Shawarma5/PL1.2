#include "color.h"

#include <cmath>
#include <cstdio>

#include "expander.h"
#include "hardware/gpio.h"
#include "hardware/pio.h"
#include "hardware/pio_instructions.h"
#include "pico/stdlib.h"

namespace color {
namespace {

constexpr uint kOutPin = 26;
constexpr int kS2Bit = 4;  // GPA4
constexpr int kS3Bit = 5;  // GPA5
constexpr uint8_t kFilterMask = (1 << kS2Bit) | (1 << kS3Bit);

constexpr uint32_t kSettleUs = 200;    // after switching filters (the sensor follows within one output period)
// counting time per filter: a full reading takes about 22-40 ms. Short, because a washer passing at
// lane speed is only under the sensor for about 35 ms (11/21 test) and a reading has to fit inside that.
// The mix is a ratio, so the window length doesn't change the reference colors.
constexpr uint32_t kWindowUs = 5000;

// mix (R%, G%, B%) measured on the test floor 11/21
struct Ref {
    Color color;
    float r, g, b;
};
constexpr Ref kRefs[] = {
    {Floor, 34.5f, 30.9f, 34.6f},
    {Magenta, 42.5f, 24.8f, 32.6f},
    {Yellow, 42.6f, 31.9f, 25.5f},
    {Cyan, 27.4f, 35.1f, 37.6f},
};
constexpr float kMaxOff = 4.5f;  // further than this from every ref = Unsure
constexpr int kConfirm = 3;      // readings in a row before current() changes

// S2, S3 for R, G, B, C (TCS3200 datasheet)
constexpr int kS2[4] = {0, 1, 0, 1};
constexpr int kS3[4] = {0, 1, 1, 0};

bool enabled = false;
uint8_t latch = 0;

PIO pio = pio0;
uint sm = 0;

int filter = 0;
bool counting = false;
uint32_t phase_start = 0;
uint32_t start_x = 0;

uint32_t freq[4] = {0, 0, 0, 0};
float shares[3] = {0, 0, 0};
Color newest = Unsure;
float newest_off = 0;
Color confirmed = Unsure;
Color pending = Unsure;
int streak = 0;
uint32_t count = 0;

// burst: a few fresh readings started on request (for a washer passing underneath)
constexpr int kMaxBurst = 8;
int burst_left = 0;
int burst_n = 0;
Color burst_colors[kMaxBurst];
float burst_offs[kMaxBurst];
bool burst_done = false;
Color burst_answer = Unsure;
int burst_agree = 0;

// the state machine counts x down by one on every rising edge of OUT
uint32_t x_now() {
    pio_sm_exec(pio, sm, pio_encode_mov(pio_isr, pio_x));
    pio_sm_exec(pio, sm, pio_encode_push(false, false));
    return pio_sm_get_blocking(pio, sm);
}

// switch filters and start counting straight away
void set_filter(int f) {
    expander::write(expander::OLATA, latch | (kS2[f] << kS2Bit) | (kS3[f] << kS3Bit));
    busy_wait_us(kSettleUs);
    start_x = x_now();
    phase_start = time_us_32();
    counting = true;
}

void finish_burst() {
    int votes[5] = {0, 0, 0, 0, 0};
    for (int k = 0; k < burst_n; k++) votes[burst_colors[k]]++;
    // most common real answer wins; floor counts, unsure doesn't
    burst_answer = Unsure;
    burst_agree = 0;
    for (int c = Floor; c <= Cyan; c++) {
        if (votes[c] > burst_agree) {
            burst_agree = votes[c];
            burst_answer = Color(c);
        }
    }
    burst_done = true;
}

void finish_reading() {
    count++;
    const float total = float(freq[R] + freq[G] + freq[B]);
    Color best = Unsure;
    float best_off = 1e9f;
    for (int i = 0; i < 3; i++) shares[i] = total > 0 ? 100.0f * float(freq[i]) / total : 0.0f;
    if (total > 0 && freq[C] > 0) {
        for (const Ref& ref : kRefs) {
            const float dr = shares[0] - ref.r, dg = shares[1] - ref.g, db = shares[2] - ref.b;
            const float off = std::sqrt(dr * dr + dg * dg + db * db);
            if (off < best_off) {
                best_off = off;
                best = ref.color;
            }
        }
    }
    newest_off = best_off;
    newest = best_off <= kMaxOff ? best : Unsure;

    if (newest == pending) {
        streak++;
    } else {
        pending = newest;
        streak = 1;
    }
    if (streak >= kConfirm) confirmed = pending;

    if (burst_left > 0) {
        burst_colors[burst_n] = newest;
        burst_offs[burst_n] = best_off;
        burst_n++;
        burst_left--;
        if (burst_left == 0) finish_burst();
    }
}

}  // namespace

bool init() {
    gpio_init(kOutPin);
    gpio_set_dir(kOutPin, GPIO_IN);
    gpio_disable_pulls(kOutPin);

    if (!expander::init()) {
        printf("color: expander not found, color sensor off\n");
        return false;
    }
    const int dir = expander::read(expander::IODIRA);
    const int lat = expander::read(expander::OLATA);
    if (dir < 0 || lat < 0) {
        printf("color: expander read failed, color sensor off\n");
        return false;
    }
    expander::write(expander::IODIRA, uint8_t(dir) & ~kFilterMask);  // GPA0-3 dip switches stay inputs
    latch = uint8_t(lat) & ~kFilterMask;

    static uint16_t program[3];
    program[0] = pio_encode_wait_pin(false, 0);
    program[1] = pio_encode_wait_pin(true, 0);
    program[2] = pio_encode_jmp_x_dec(0);
    pio_program_t prog{};
    prog.instructions = program;
    prog.length = 3;
    prog.origin = -1;
    const int offset = pio_add_program(pio, &prog);
    sm = pio_claim_unused_sm(pio, true);
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_in_pins(&c, kOutPin);
    sm_config_set_wrap(&c, offset, offset + 2);
    pio_sm_init(pio, sm, offset, &c);
    pio_sm_clear_fifos(pio, sm);
    pio_sm_set_enabled(pio, sm, true);

    enabled = true;
    filter = 0;
    set_filter(filter);
    return true;
}

void update() {
    if (!enabled || !counting) return;
    const uint32_t now = time_us_32();
    if (now - phase_start < kWindowUs) return;
    const uint32_t edges = start_x - x_now();
    const uint32_t elapsed = time_us_32() - phase_start;
    freq[filter] = uint32_t(uint64_t(edges) * 1000000u / elapsed);
    filter++;
    if (filter == 4) {
        filter = 0;
        finish_reading();
    }
    set_filter(filter);
}

void start_burst(int n) {
    if (!enabled) return;
    if (n > kMaxBurst) n = kMaxBurst;
    burst_left = n;
    burst_n = 0;
    burst_done = false;
    filter = 0;  // start a fresh reading now
    set_filter(filter);
}

bool burst_busy() { return burst_left > 0; }
bool burst_ready() { return burst_done; }
Color burst_color() { return burst_answer; }
int burst_votes() { return burst_agree; }
int burst_size() { return burst_n; }
Color burst_reading(int k) { return burst_colors[k]; }
float burst_off(int k) { return burst_offs[k]; }
void burst_clear() { burst_done = false; }
bool on() { return enabled; }

Color current() { return confirmed; }
Color latest() { return newest; }
float off_by() { return newest_off; }
uint32_t hz(int f) { return freq[f]; }
float mix(int f) { return f < 3 ? shares[f] : 0.0f; }
uint32_t reading_count() { return count; }

const char* name(Color c) {
    switch (c) {
        case Floor: return "floor";
        case Magenta: return "magenta";
        case Yellow: return "yellow";
        case Cyan: return "cyan";
        default: return "unsure";
    }
}

}  // namespace color
