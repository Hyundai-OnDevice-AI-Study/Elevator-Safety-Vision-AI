#include "Config.h"
#include "State.h"
#include "Hardware.h"
#include "Protocol.h"
#include "Door.h"
#include "Motion.h"
#include "Rescue.h"
#include "Buttons.h"

void control_motor(int pwm_positive, int pwm_negative, int speed) {
    speed = constrain(speed, -MAX_DUTY, MAX_DUTY);
    if (speed >= 0) {
        ledcWrite(pwm_negative, 0);
        ledcWrite(pwm_positive, speed);
    } else {
        ledcWrite(pwm_positive, 0);
        ledcWrite(pwm_negative, -speed);
    }
}

void servo_write_deg(int deg) {
    deg = constrain(deg, 0, 180);
    int duty = (int)(deg * 99.0 / 180 + 25);
    ledcWrite(PIN_SERVO, duty);
}

void SaveFloor(int fl){
    prefs.putInt("floor", fl);
}

void initialize_floor() {
    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    targetFloor = currentFloor;
    moveFloor = 0;
    fault = false;
    log_line("Initialization Complete");
    Serial.print("Current Floor: ");
    Serial.println(currentFloor);
}

void init_hardware() {
    pinMode(PIN_SELECT, INPUT);
    pinMode(PIN_EXECUTE, INPUT);

    ledcAttach(MOTOR1_POS, MOTOR_FREQ, BITS);
    ledcAttach(MOTOR1_NEG, MOTOR_FREQ, BITS);
    ledcAttach(MOTOR2_POS, MOTOR_FREQ, BITS);
    ledcAttach(MOTOR2_NEG, MOTOR_FREQ, BITS);
    ledcAttach(PIN_SERVO, SERVO_FREQ, BITS);

    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC, ADC_11db);

    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    control_motor(MOTOR2_POS, MOTOR2_NEG, 0);

    servo_write_deg(CLOSE_ANGLE);
    delay(1000);

    

}

void init_position() {
    prefs.begin("elevator", false);
    currentFloor = prefs.getInt("floor", MIN_FLOOR);
    initialize_floor();
}
