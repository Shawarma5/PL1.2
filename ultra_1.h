#pragma once

#include <cstdint>

// Ultrasonic distance sensor (HC-SR04 style): trigger on expander GPB7, echo on GP28.
// GP28 is 3.3 V only: if the sensor runs on 5 V its echo is 5 V, so it needs a divider
// (like the color sensor's 2.2k / 3.3k) before GP28.
// Pings every 60 ms without blocking: the echo is timed by a pin interrupt.
namespace ultra {

void init();    // after the expander is up
void update();  // call every loop

float distance_cm();  // latest reading, -1 if nothing in range / no echo yet
bool fresh();         // a good reading in the last 200 ms
bool on();            // false if the expander didn't answer
uint32_t pings();     // sent so far
uint32_t echoes();    // heard back so far (0 with pings going out = check wiring, power, the divider)

}  // namespace ultra
