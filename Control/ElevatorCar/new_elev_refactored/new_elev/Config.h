#pragma once

const char * const FW_VERSION = "car-0.8.1";
const int PROTO_VERSION = 2;

// true : bench test without the Pi (buttons work even if no Pi heartbeat).
// false: departures are blocked while the Pi heartbeat is missing (PROTOCOL 5).
const bool HW_TEST_MODE = false;

// ==================================================
// 1. Pins
// ==================================================

const int MOTOR1_POS = 13;
const int MOTOR1_NEG = 16;
const int MOTOR2_POS = 14;
const int MOTOR2_NEG = 17;

const int PIN_SERVO   = 18;
const int PIN_SELECT  = 35;
const int PIN_EXECUTE = 34;
const int PIN_ADC     = 32;

const int MOTOR_FREQ = 500;
const int SERVO_FREQ = 50;
const int BITS = 10;
const int MAX_DUTY = 1023;

// ==================================================
// 2. Elevator Configuration
// ==================================================

const int MIN_FLOOR = 1;
const int MAX_FLOOR = 3;

const int FLOOR_THRESHOLD = 200;     // adc < this  : on a floor marker
const int FLOOR_RELEASE = 250;       // adc >= this : left the marker

const int NORMAL_SPEED = 600;
const int WARNING_SPEED = 400;       // PROTOCOL "SLOW_SPEED"
const int RESCUE_SPEED = 600;

const int OPEN_ANGLE = 178;
const int CLOSE_ANGLE = 2;

const unsigned long RAMP_MS = 900;

const unsigned long DOOR_OPEN_MS = 500;
const unsigned long DOOR_CLOSE_MS = 500;
const unsigned long DOOR_HOLD_MS = 2000;

const unsigned long TRIP_TIMEOUT_MS = 15000;     // doubled for a slowed trip
const unsigned long RESCUE_TIMEOUT_MS = 8000;
const unsigned long RESCUE_WAIT_MS = 500;        // pause after the stop before reversing

const unsigned long HB_PERIOD_MS = 200;
const unsigned long PI_TIMEOUT_MS = 600;

const unsigned long BUTTON_DEBOUNCE_MS = 50;
const unsigned long ADC_SAMPLE_MS = 10;

