#pragma once

#include <cstdint>

#include "color.h"

// washer finding: inductive sensors on the expander (1 = front on GPB0, 2 = back on GPB1, low = metal).
// When the sensor leading in the direction of travel sees metal, the color sensor takes a burst of
// readings after a delay (the time for the washer to reach it), while the rover keeps driving.
namespace washer {

enum Sensor { FRONT = 0, BACK = 1 };

void init();    // after color::init()
void update();  // call every loop

void set_direction(int dir);  // +1 forward, -1 backward, 0 stopped / strafing / turning
int direction();

void change_delay(int delta_ms);  // the current driving direction's sensor, or both when not driving straight
uint32_t delay_ms(int sensor);

bool metal(int sensor);           // live inductive reading
uint32_t found();                 // washers color-checked so far
color::Color last_color();

}  // namespace washer
