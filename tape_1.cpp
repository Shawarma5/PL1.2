
#include "tape.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"

namespace tape {
namespace {

constexpr unsigned int kPins[kCount] = {17, 18, 19, 20};

//order bl br fl fr, from the test floor 11/21: halfway between each sensor's highest tape and lowest floor reading
constexpr uint32_t kThresholdUs[kCount] = {2210, 1490, 1940, 1300};

constexpr uint32_t kTimeoutUs = 3000;  //no read
constexpr uint32_t kChargeUs = 10;     // cap charge
constexpr uint32_t kPeriodUs = 10000;  // one reading every 10 ms
constexpr int kConfirm = 2;            // readings in a row before on_tape() changes

uint32_t pin_mask = 0;
uint32_t last_us = 0;

uint32_t readings[kCount];
bool on[kCount];
int streak[kCount];
uint32_t count = 0;

//charge all four, then time each one draining (polled, no interrupts)
void read_all() {
    gpio_put_masked(pin_mask, pin_mask);
    gpio_set_dir_out_masked(pin_mask);
    busy_wait_us(kChargeUs);
    gpio_set_dir_in_masked(pin_mask);

    const uint32_t start = time_us_32();
    uint32_t pending = (1u << kCount) - 1;
    for (int i = 0; i < kCount; i++) readings[i] = kTimeoutUs;

    while (pending) {
        const uint32_t t = time_us_32() - start;
        if (t >= kTimeoutUs) break;
        const uint32_t levels = gpio_get_all();
        for (int i = 0; i < kCount; i++) {
            if ((pending & (1u << i)) && !(levels & (1u << kPins[i]))) {
                readings[i] = t;
                pending &= ~(1u << i);
            }
        }
    }

    for (int i = 0; i < kCount; i++) {
        const bool looks_like_tape = readings[i] < kThresholdUs[i];
        if (looks_like_tape == on[i]) {
            streak[i] = 0;
        } else if (++streak[i] >= kConfirm) {
            on[i] = looks_like_tape;
            streak[i] = 0;
        }
    }
    count++;
}

}

void init() {
    for (int i = 0; i < kCount; i++) {
        gpio_init(kPins[i]);
        gpio_disable_pulls(kPins[i]);
        pin_mask |= 1u << kPins[i];
        readings[i] = kTimeoutUs;
        on[i] = false;
        streak[i] = 0;
    }
    read_all();
    last_us = time_us_32();
}

void update() {
    if (time_us_32() - last_us >= kPeriodUs) {
        last_us = time_us_32();
        read_all();
    }
}

uint32_t raw(int sensor) { return readings[sensor]; }
bool on_tape(int sensor) { return on[sensor]; }
bool on_tape_now(int sensor) { return readings[sensor] < kThresholdUs[sensor]; }
bool any_on_tape() { return on[BL] || on[BR] || on[FL] || on[FR]; }
uint32_t reading_count() { return count; }

}
