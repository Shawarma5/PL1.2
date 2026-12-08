#pragma once

#include <cstdint>

// speed matching: each wheel's power is nudged until its encoder rpm matches the target
// wheel order FL FR BL BR, same as encoder:: and the motors[] array in rover.cpp
namespace speed {

void start(float rpm);                // all four wheels at this rpm (negative = backward)
// a target per wheel (negative = backward). boost = heavy move like strafing: each newly started
// wheel gets a strong push (about 80% at 120 rpm) that matching then eases down, and matching may
// add up to 50% power instead of 32% if the wheels need it to hold speed
// brake_zeros = wheels with a 0 target brake (hold still) instead of coasting
void set_targets(const float rpm[4], bool boost = false, bool brake_zeros = false);
void brake(uint32_t ms);  // stop: all four brake for ms (both H-bridge inputs high), then coast and matching ends
void change(float delta_rpm);         // raise / lower every target while running
void stop();

bool active();
int fault();        // wheel that stopped speed matching by showing no movement, or -1
void clear_fault();
float target(int wheel);
bool update();         // call every loop; true when new motor levels are ready
int level(int wheel);  // signed PWM level for that wheel's motor (62500 = full), or kBrake
constexpr int kBrake = 0x7fffffff;  // level() value meaning "brake this motor": use Motor::setBrake()

}  // namespace speed
