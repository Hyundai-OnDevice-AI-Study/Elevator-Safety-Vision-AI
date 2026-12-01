#pragma once
#include <Arduino.h>
void control_motor(int pwm_positive, int pwm_negative, int speed);
void servo_write_deg(int deg);
void SaveFloor(int fl);
void initialize_floor();
void init_hardware();
void init_position();
