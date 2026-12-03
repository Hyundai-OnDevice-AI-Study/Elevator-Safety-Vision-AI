#pragma once
#include <Arduino.h>

void control_motor(int positive, int negative, int speed);
void stopMotor();
void beginRamp(int speed, unsigned long now);
void updateRamp(unsigned long now);
void startMovement(int dir, unsigned long now);
void updateMotor(unsigned long now);
