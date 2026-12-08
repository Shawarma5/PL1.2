#pragma once

#include "color.h"

// Autonomous run (lawnmower over the field). Uses speed matching for every move, the tape
// sensors for the field edges, the washer module for washers, and the arm for pickups.
//
// 1. Start: nudge forward away from the bucket.
// 2. Find the edge: strafe right until the back-right tape sensor is on tape.
// 3. Align: pivot left around the back-right corner until the back-left sensor is on tape too.
//    The rover now has its back on one edge, facing straight across the field.
// 4. Lanes: drive across with the arm on the trailing side, watching for washers of the team
//    color (kTeamColor in nav.cpp). A team-color washer is picked up when it reaches the magnet.
//    At the far edge, square up on the tape, back off, shift right one lane, and drive back the
//    other way (arm swapped to the other side, the other inductive sensor leading).
// 5. Done when a lane shift reaches the right edge of the field.
namespace nav {

void init();
void update();  // call every loop, after the sensor updates and before speed::update()

void start_full();        // the whole run
void start_align_only();  // steps 1-3, then stop (for testing the start)
// Functionality test: drive straight forward, pick up the first washer of color c (stop and grab
// kFtPickupDelayMs after its color is read), make sure the ultrasonic shows room to swing the arm to
// the front (backing up if not), lift it into the bin, put the arm back, creep up to the bucket and tip
// the bin into it.
void start_functionality(color::Color c);
void stop(const char* why);

bool running();
color::Color team();
void print_status();

}  // namespace nav
