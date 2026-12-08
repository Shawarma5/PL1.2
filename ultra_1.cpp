#include "ultra.h"

#include <cstdio>

#include "expander.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "pico/stdlib.h"

namespace ultra {
namespace {

constexpr uint kEchoPin = 28;           // GP28: must see 3.3 V, not 5 V
constexpr uint8_t kTrigBit = 1 << 7;    // expander GPB7
constexpr uint32_t kPeriodUs = 60000;   // one ping every 60 ms (the sensor needs about that between pings)
constexpr uint32_t kMaxEchoUs = 30000;  // about 5 m; a longer echo = nothing in range
constexpr uint32_t kFreshUs = 200000;
constexpr float kUsPerCm = 58.0f;       // sound there and back

bool ready = false;
uint8_t latch = 0;
uint32_t last_ping = 0;

volatile uint32_t rise_us = 0;
volatile uint32_t width_us = 0;
volatile bool high = false;
volatile bool got = false;

float dist = -1;
uint32_t dist_at = 0;
uint32_t sent = 0;
uint32_t heard = 0;

// echo pin goes high when the ping leaves and low when it comes back: time the high part
void echo_irq() {
    const uint32_t events = gpio_get_irq_event_mask(kEchoPin);
    if (events & GPIO_IRQ_EDGE_RISE) {
        gpio_acknowledge_irq(kEchoPin, GPIO_IRQ_EDGE_RISE);
        rise_us = time_us_32();
        high = true;
    }
    if (events & GPIO_IRQ_EDGE_FALL) {
        gpio_acknowledge_irq(kEchoPin, GPIO_IRQ_EDGE_FALL);
        if (high) {
            width_us = time_us_32() - rise_us;
            high = false;
            got = true;
        }
    }
}

}  // namespace

void init() {
    if (!expander::init()) {
        printf("ultrasonic: expander not found, off\n");
        return;
    }
    const int io = expander::read(expander::IODIRB);
    const int lat = expander::read(expander::OLATB);
    if (io < 0 || lat < 0) return;
    latch = uint8_t(lat) & ~kTrigBit;
    expander::write(expander::OLATB, latch);                     // trigger low
    expander::write(expander::IODIRB, uint8_t(io) & ~kTrigBit);  // GPB7 output, the rest of port B untouched

    gpio_init(kEchoPin);
    gpio_set_dir(kEchoPin, GPIO_IN);
    gpio_pull_down(kEchoPin);  // reads low (no echoes) if nothing is connected
    gpio_add_raw_irq_handler(kEchoPin, echo_irq);
    gpio_set_irq_enabled(kEchoPin, GPIO_IRQ_EDGE_RISE | GPIO_IRQ_EDGE_FALL, true);
    irq_set_enabled(IO_IRQ_BANK0, true);
    ready = true;
}

void update() {
    if (!ready) return;
    const uint32_t now = time_us_32();
    if (got) {
        got = false;
        heard++;
        const uint32_t w = width_us;
        dist = w < kMaxEchoUs ? float(w) / kUsPerCm : -1;
        dist_at = now;
    }
    if (now - last_ping < kPeriodUs) return;
    if (high && now - rise_us < kMaxEchoUs + 10000) return;  // still timing the last echo
    last_ping = now;
    high = false;
    // the trigger needs to be high for at least 10 us: each I2C write takes about 70 us, so this is plenty
    expander::write(expander::OLATB, latch | kTrigBit);
    expander::write(expander::OLATB, latch);
    sent++;
}

float distance_cm() { return dist; }
bool fresh() { return dist >= 0 && time_us_32() - dist_at < kFreshUs; }
bool on() { return ready; }
uint32_t pings() { return sent; }
uint32_t echoes() { return heard; }

}  // namespace ultra
