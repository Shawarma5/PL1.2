#include <stdio.h>
#include <cstdlib>
#include "pico/stdlib.h"
#include <hardware/pwm.h>
#include "overcurrent.h"  
#include "tape.h"
#include "arm.h"
#include "color.h"
#include "encoder.hpp"
#include "speed.h"
#include "washer.h"
#include "ultra.h"
#include "nav.h"
#include <math.h> 

uint fr_a = 8, fr_b = 9, //front right motor pins
     fl_a = 4, fl_b = 5, //front left motor pins
     br_a = 6, br_b = 7, //back right motor pins
     bl_a = 2, bl_b = 3; //back left motor pins

//put other pin definitions here

//MIN Speed 20000

class Motor {
    public:
        Motor(uint pin_positive, uint pin_negative) 
        :   pin_positive(pin_positive), 
            pin_negative(pin_negative)
        {
            gpio_set_function(pin_positive, GPIO_FUNC_PWM);
            gpio_set_function(pin_negative, GPIO_FUNC_PWM);

            //get the pwm slice for each pin, 8 slices in total, each slice has 2 channels, A and B
            pwm_slice = pwm_gpio_to_slice_num(pin_positive);

            //enable the pwm for each slice, this will start the pwm signal on the pins
            pwm_set_enabled(pwm_slice, true);

            //set the pwm frequency to 1kHz, this will set the period of the pwm signal to 1ms
            pwm_set_clkdiv(pwm_slice, 2.0f);
            pwm_set_wrap(pwm_slice, 62499);
        }

        //set the speed of the motor using PWM
        void setSpeed(int speed) {

            /* this will probably be the class and function that handles the endocing, we will need to define how fast we want our
             speed to be (some arbitrary value) figure out how many ticks that is per second and use a basic error 
             correction calculation to accomodate. */

            switch (speed) {
                case 0: //no current or voltage accross the motor
                    pwm_set_chan_level(pwm_slice, 0, 0);
                    pwm_set_chan_level(pwm_slice, 1, 0);
                    break;
                default:
                    switch (speed > 0){
                        case true: //forward
                            pwm_set_chan_level(pwm_slice, 0, std::abs(speed));
                            pwm_set_chan_level(pwm_slice, 1, 0);
                            break;
                    
                        case false: //reverse
                            pwm_set_chan_level(pwm_slice, 0, 0);
                            pwm_set_chan_level(pwm_slice, 1, std::abs(speed));
                            break;
                    }
                    break;
            }
//           printf("speed: %d\n", speed);
        }

        //set the motor to brake mode, voltage and no current accross the motor
        void setBrake() {
            pwm_set_chan_level(pwm_slice, 0, 62500);
            pwm_set_chan_level(pwm_slice, 1, 62500);
        }

        //int error_correction(int desired_speed, int actual_speed) {}

    private:
        uint pin_positive;        
        uint pin_negative;

        uint pwm_slice;
};

class chassis {
    public:
        chassis(Motor front_left_motor, Motor front_right_motor, 
            Motor back_left_motor, Motor back_right_motor)
        :   front_left_motor(front_left_motor),
            front_right_motor(front_right_motor),
            back_left_motor(back_left_motor),
            back_right_motor(back_right_motor) {}

    void move( int magnitude, int direction) {
        constexpr double pi = 3.14159265358979323846;
        front_left_speed = magnitude * cos(direction + pi/4);
        front_right_speed = magnitude * cos(direction - pi/4);
        back_left_speed = magnitude * cos(direction - pi/4);
        back_right_speed = magnitude * cos(direction + pi/4);

        front_left_motor.setSpeed(front_left_speed);
        front_right_motor.setSpeed(front_right_speed);
        back_left_motor.setSpeed(back_left_speed);
        back_right_motor.setSpeed(back_right_speed);
    }

    private:
        Motor front_left_motor;
        Motor front_right_motor;
        Motor back_left_motor;
        Motor back_right_motor;

        int front_left_speed;
        int front_right_speed;
        int back_left_speed;
        int back_right_speed;

};

int main() {
    //init stdio
    stdio_init_all();

    Motor front_right_motor(fr_a, fr_b);
    Motor front_left_motor(fl_a, fl_b);
    Motor back_right_motor(br_a, br_b);
    Motor back_left_motor(bl_a, bl_b);

    // start oc before motors
    oc::init();
    bool oc_was_ok = true;

    tape::init();
    arm::init();
    color::init();
    washer::init();
    ultra::init();

    encoder::init();
    nav::init();

    Motor* motors[4] = {&front_left_motor, &front_right_motor, &back_left_motor, &back_right_motor};
    int test_speed = 40000;

    // true while speed matching is driving the motors; when it stops (fault, or the autonomous run
    // stopping it) the main loop turns the motors off
    bool speed_was_on = false;

    //stop and pause first so a direction change never switches straight over
    auto drive_all = [&](int speed) {
        speed::stop();
        speed_was_on = false;
        washer::set_direction(speed > 0 ? 1 : (speed < 0 ? -1 : 0));
        for (Motor* m : motors) m->setSpeed(0);
        sleep_ms(20);
        if (speed != 0) {
            for (Motor* m : motors) m->setSpeed(speed);
        }
    };

    // one wheel at a time, to check each motor turns the right wheel and matches its encoder
    const char* wheel_names[4] = {"FL", "FR", "BL", "BR"};
    const uint wheel_pins[4][2] = {{fl_a, fl_b}, {fr_a, fr_b}, {bl_a, bl_b}, {br_a, br_b}};
    int wheel_test = -1;
    uint32_t wheel_test_end = 0;
    uint32_t wheel_test_edges[4];
    auto start_wheel_test = [&](int w) {
        drive_all(0);
        for (int i = 0; i < 4; i++) wheel_test_edges[i] = encoder::edges(i);
        motors[w]->setSpeed(test_speed);
        wheel_test = w;
        wheel_test_end = to_ms_since_boot(get_absolute_time()) + 1500;
        printf("wheel test: %s motor (GP%u/GP%u) forward for 1.5 s - check that wheel turns, the way that drives the rover forward\n",
               wheel_names[w], wheel_pins[w][0], wheel_pins[w][1]);
    };

    const float match_rpm = 120;
    bool show_tape = false, show_enc = false, show_color = false, show_speed = false, show_ind = false, show_ultra = false;
    uint32_t last_print = 0;

    // mecanum strafe right = FL forward, FR back, BL back, BR forward; left is the opposite.
    // If l / r slide the wrong way, set kStrafeFlip to -1. If the rover turns or drifts a lot
    // instead of sliding sideways, a wheel's rollers are probably mounted the wrong way round.
    constexpr int kStrafeFlip = 1;
    const int strafe_right[4] = {1, -1, -1, 1};  // FL FR BL BR
    // strafing loads the wheels more than driving straight (the rollers scrub sideways), so it gets more power
    const int strafe_power = 50000;              // fixed-power strafe (L / R): 80%, f / b use 64%

    // side +1 = right, -1 = left, at fixed power like f / b
    auto strafe_fixed = [&](int side) {
        wheel_test = -1;
        drive_all(0);  // stops speed matching, washer direction "not straight", 20 ms pause
        for (int i = 0; i < 4; i++) motors[i]->setSpeed(side * kStrafeFlip * strafe_right[i] * strafe_power);
        printf("strafe %s at fixed power (%d%%)\n", side > 0 ? "right" : "left", strafe_power * 100 / 62500);
    };

    // with speed matching like g, so the wheels turn at the same speed and the rover slides straight.
    // Each wheel starts with a strong push (about 80%) so it doesn't stall, then matching brings it
    // down to whatever holds the target speed.
    auto strafe_matched = [&](int side) {
        wheel_test = -1;
        if (!speed::active()) drive_all(0);  // never switch a running motor straight into reverse
        float rpm[4];
        for (int i = 0; i < 4; i++) rpm[i] = float(side * kStrafeFlip * strafe_right[i]) * match_rpm;
        speed::set_targets(rpm, true);
        washer::set_direction(0);  // the inductive sensors are front / back, so no color reads sideways
        show_speed = true;
        printf("strafe %s with speed matching at %.0f rpm (starts with a strong push, then settles)\n",
               side > 0 ? "right" : "left", (double)match_rpm);
    };
    // turn in place with speed matching: side +1 = right (clockwise), -1 = left
    auto rotate_matched = [&](int side) {
        wheel_test = -1;
        if (!speed::active()) drive_all(0);
        const float rpm[4] = {side * match_rpm, -side * match_rpm, side * match_rpm, -side * match_rpm};  // FL FR BL BR
        speed::set_targets(rpm, true);
        washer::set_direction(0);
        show_speed = true;
        printf("rotate %s with speed matching at %.0f rpm\n", side > 0 ? "right" : "left", (double)match_rpm);
    };

    // start an autonomous run: everything else stops first
    auto start_run = [&](bool full) {
        if (!oc_was_ok) {
            printf("run: the overcurrent latch is tripped - can't start\n");
            return;
        }
        wheel_test = -1;
        show_speed = false;
        drive_all(0);
        if (full) nav::start_full();
        else nav::start_align_only();
    };

    // functionality test: F, then type the washer color and press Enter
    bool entering_color = false;
    char color_buf[16];
    int color_len = 0;
    uint32_t color_prompt_at = 0;
    auto start_functionality = [&](const char* typed) {
        color::Color c = color::Unsure;
        char first = typed[0];
        if (first >= 'A' && first <= 'Z') first = char(first - 'A' + 'a');
        if (first == 'm') c = color::Magenta;
        else if (first == 'y') c = color::Yellow;
        else if (first == 'c') c = color::Cyan;
        if (c == color::Unsure) {
            printf("\"%s\" isn't magenta, yellow or cyan - functionality test cancelled\n", typed);
            return;
        }
        if (!oc_was_ok) {
            printf("run: the overcurrent latch is tripped - can't start\n");
            return;
        }
        wheel_test = -1;
        show_speed = false;
        drive_all(0);
        nav::start_functionality(c);
    };

    const char* help = "commands: f forward, b back, s stop, t tape, o oc status, h help\n"
                       "arm: p pickup (magnet on, to drop, release, falls to front), m magnet, a other side, d to drop, k arm is at back, w status\n"
                       "bin: [ ] step -/+ 25 us and hold ({ } for 100 us), V this is rest, N this is dropoff, n dropoff, v back to rest, x limp\n"
                       "washers: i inductive readout, < > color delay -/+ 25 ms (for the way it's driving: f/g forward, b backward)\n"
                       "c color readout, e encoder readout (counts reset when it starts)\n"
                       "g go forward with speed matching (+ / - change the rpm), 1 2 3 4 test FL FR BL BR alone\n"
                       "strafe: l / r left / right with speed matching (+ / - change the rpm), L / R left / right at fixed power (80%)\n"
                       "rotate: , left  . right (speed matching)    u ultrasonic readout\n"
                       "autonomous: M full run, A start + align only, F functionality test (then type the color + Enter) - any key stops a run\n";
    sleep_ms(2000);
    printf("%s", help);
    printf("team color: %s (kTeamColor at the top of nav.cpp)\n", color::name(nav::team()));

    while (true) {
        // check oc latch every loop
        bool oc_ok = oc::motors_allowed();
        if (!oc_ok && oc_was_ok) {
            printf("trip #%lu, motors stopped\n", (unsigned long)oc::trip_count());
            nav::stop("overcurrent latch tripped");
            drive_all(0);
            wheel_test = -1;
            show_speed = false;
        }
        if (oc_ok && !oc_was_ok) {
            printf("clear\n");
        }
        oc_was_ok = oc_ok;

        tape::update();
        arm::update();
        color::update();
        encoder::update();
        washer::update();
        ultra::update();
        nav::update();
        if (speed::update()) {
            for (int i = 0; i < 4; i++) {
                const int lvl = speed::level(i);
                if (lvl == speed::kBrake) motors[i]->setBrake();  // both inputs high: the bridge shorts the motor to stop it
                else motors[i]->setSpeed(lvl);
            }
            if (!speed::active()) washer::set_direction(0);
            if (speed::fault() >= 0) {
                printf("speed matching stopped: %s showed no movement for 1.5 s (wheel stuck, or its encoder isn't reading)\n",
                       wheel_names[speed::fault()]);
                speed::clear_fault();
            }
        }
        if (speed_was_on && !speed::active()) {
            for (Motor* m : motors) m->setSpeed(0);  // matching was stopped elsewhere: don't leave the motors running
        }
        speed_was_on = speed::active();

        //serial test commands
        int ch = getchar_timeout_us(0);
        if (entering_color) {  // typing the functionality test's washer color
            if (ch == '\r' || ch == '\n') {
                if (color_len > 0) {  // (an empty line, like the Enter after F, keeps waiting)
                    color_buf[color_len] = 0;
                    entering_color = false;
                    start_functionality(color_buf);
                }
            } else if (ch >= 0 && color_len < int(sizeof color_buf) - 1) {
                color_buf[color_len++] = char(ch);
            }
            if (entering_color && to_ms_since_boot(get_absolute_time()) - color_prompt_at > 30000) {
                entering_color = false;
                printf("functionality test cancelled (no color typed)\n");
            }
            ch = PICO_ERROR_TIMEOUT;
        }
        if (ch >= 0 && nav::running()) {
            nav::stop("key pressed");
            ch = PICO_ERROR_TIMEOUT;  // the key only stops the run
        }
        switch (ch) {
            case 'f': drive_all(test_speed); break;
            case 'b': drive_all(-test_speed); break;
            case 's': drive_all(0); arm::stop(); wheel_test = -1; show_speed = false; break;
            case 'g':
                if (oc_ok) {
                    wheel_test = -1;
                    if (!speed::active()) drive_all(0);  // e.g. after b: pause before reversing
                    speed::start(match_rpm);
                    washer::set_direction(1);
                    show_speed = true;
                }
                break;
            case 'M': start_run(true); break;
            case 'F':
                entering_color = true;
                color_len = 0;
                color_prompt_at = to_ms_since_boot(get_absolute_time());
                printf("functionality test: type the washer color (magenta, yellow or cyan - or m, y, c) and press Enter\n");
                break;
            case 'A': start_run(false); break;
            case ',': if (oc_ok) rotate_matched(-1); break;
            case '.': if (oc_ok) rotate_matched(1); break;
            case 'u': show_ultra = !show_ultra; break;
            case 'l': if (oc_ok) strafe_matched(-1); break;
            case 'r': if (oc_ok) strafe_matched(1); break;
            case 'L': if (oc_ok) strafe_fixed(-1); break;
            case 'R': if (oc_ok) strafe_fixed(1); break;
            case '+': case '=': speed::change(10); break;
            case '-': speed::change(-10); break;
            case '1': case '2': case '3': case '4':
                if (wheel_test >= 0) printf("wheel test still running - wait for its result, or s to stop\n");
                else if (oc_ok) start_wheel_test(ch - '1');
                break;
            case 't': show_tape = !show_tape; break;
            case 'c': show_color = !show_color; break;
            case 'e':
                show_enc = !show_enc;
                if (show_enc) encoder::reset();
                break;
            case 'o': printf("oc %s, trips %lu\n", oc_ok ? "ok" : "LATCHED", (unsigned long)oc::trip_count()); break;
            case 'h': printf("%s", help); break;
            case 'p': arm::pickup_and_drop(); break;
            case 'm': arm::magnet(!arm::magnet_on()); break;
            case 'a': arm::to_other_side(); break;
            case 'd': arm::to_drop(); break;
            case 'k': arm::set_at_back(); break;
            case 'w': {
                char bin_txt[40] = "limp";
                if (arm::bin_pulse()) {
                    snprintf(bin_txt, sizeof bin_txt, "holding at %d us%s", arm::bin_pulse(), arm::bin_busy() ? " (moving)" : "");
                }
                printf("arm at %s%s, magnet %s, bin %s, washers found %lu\n",
                       arm::side_name(), arm::busy() ? " (moving)" : "", arm::magnet_on() ? "on" : "off",
                       bin_txt, (unsigned long)washer::found());
                nav::print_status();
                break;
            }
            case '[': arm::bin_jog(-1); break;
            case ']': arm::bin_jog(1); break;
            case '{': arm::bin_jog(-4); break;
            case '}': arm::bin_jog(4); break;
            case 'n': arm::bin_dump(); break;
            case 'v': arm::bin_return(); break;
            case 'N': arm::bin_save_dump(); break;
            case 'V': arm::bin_mark_rest(); break;
            case 'x': arm::bin_off(); break;
            case 'i': show_ind = !show_ind; break;
            case '<': washer::change_delay(-25); break;
            case '>': washer::change_delay(25); break;
            default: break;
        }

        uint32_t now = to_ms_since_boot(get_absolute_time());
        if (wheel_test >= 0 && (int32_t)(now - wheel_test_end) >= 0) {
            motors[wheel_test]->setSpeed(0);
            uint32_t moved[4];
            int most = 0;
            printf("  encoders turned:");
            for (int i = 0; i < 4; i++) {
                moved[i] = encoder::edges(i) - wheel_test_edges[i];
                if (moved[i] > moved[most]) most = i;
                printf(" %s %.2f", wheel_names[i], moved[i] / (double)encoder::kEdgesPerTurn);
            }
            if (moved[most] < 4) printf(" -> no encoder moved: did the wheel turn?\n");
            else if (most == wheel_test) printf(" -> %s motor matches the %s encoder\n", wheel_names[wheel_test], wheel_names[most]);
            else printf(" -> %s motor moved the %s encoder: motor or encoder pins are swapped\n", wheel_names[wheel_test], wheel_names[most]);
            wheel_test = -1;
        }
        if (!speed::active()) show_speed = false;
        if ((show_tape || show_enc || show_color || show_speed || show_ind || show_ultra) && now - last_print >= 200) {
            last_print = now;
            if (show_tape) {
                printf("tape BL %4lu%s BR %4lu%s FL %4lu%s FR %4lu%s\n",
                       (unsigned long)tape::raw(tape::BL), tape::on_tape(tape::BL) ? "*" : " ",
                       (unsigned long)tape::raw(tape::BR), tape::on_tape(tape::BR) ? "*" : " ",
                       (unsigned long)tape::raw(tape::FL), tape::on_tape(tape::FL) ? "*" : " ",
                       (unsigned long)tape::raw(tape::FR), tape::on_tape(tape::FR) ? "*" : " ");
            }
            if (show_color) {
                printf("color R %5.1fk G %5.1fk B %5.1fk C %5.1fk | mix %2.0f %2.0f %2.0f | now %s (off %.1f) | confirmed %s\n",
                       color::hz(color::R) / 1000.0, color::hz(color::G) / 1000.0, color::hz(color::B) / 1000.0, color::hz(color::C) / 1000.0,
                       (double)color::mix(color::R), (double)color::mix(color::G), (double)color::mix(color::B),
                       color::name(color::latest()), (double)color::off_by(), color::name(color::current()));
            }
            if (show_ultra) {
                if (!ultra::on()) printf("ultrasonic: off (expander not found)\n");
                else if (ultra::fresh()) printf("ultrasonic %.1f cm (pings %lu, echoes %lu)\n", (double)ultra::distance_cm(),
                                                (unsigned long)ultra::pings(), (unsigned long)ultra::echoes());
                else printf("ultrasonic: no reading (pings %lu, echoes %lu%s)\n", (unsigned long)ultra::pings(),
                            (unsigned long)ultra::echoes(), ultra::echoes() ? "" : " - check wiring, power, and the 3.3 V divider on the echo");
            }
            if (show_ind) {
                printf("inductive front %s, back %s | moving %s | color delay front %lu ms, back %lu ms\n",
                       washer::metal(washer::FRONT) ? "METAL" : "clear", washer::metal(washer::BACK) ? "METAL" : "clear",
                       washer::direction() > 0 ? "forward" : (washer::direction() < 0 ? "backward" : "not straight"),
                       (unsigned long)washer::delay_ms(washer::FRONT), (unsigned long)washer::delay_ms(washer::BACK));
            }
            if (show_speed) {
                printf("match %3.0frpm |", (double)std::fabs(speed::target(0)));
                for (int i = 0; i < 4; i++) {
                    const int lvl = speed::level(i);
                    if (lvl == speed::kBrake) printf(" %s %3.0frpm brake |", wheel_names[i], (double)encoder::rpm(i));
                    else printf(" %s %3.0frpm %3d%% |", wheel_names[i], (double)encoder::rpm(i), std::abs(lvl) * 100 / 62500);
                }
                printf("\n");
            }
            if (show_enc) {
                const char* names[4] = {"FL", "FR", "BL", "BR"};
                for (int i = 0; i < encoder::kCount; i++) {
                    printf("%s %5.2ft %3.0frpm%s %4lu%c  ", names[i], (double)encoder::turns(i), (double)encoder::rpm_checked(i),
                           encoder::suspect(i) ? "?" : " ", (unsigned long)encoder::raw(i), encoder::white(i) ? 'W' : 'S');
                }
                printf("\n");
            }
        }

        sleep_ms(5);
    }
}
