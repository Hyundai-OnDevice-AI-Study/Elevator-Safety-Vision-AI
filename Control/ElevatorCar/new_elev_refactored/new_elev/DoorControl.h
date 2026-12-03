#pragma once
#include <Arduino.h>

void servo_write_deg(int deg);
bool canOpenDoor();
void requestDoorOpen();
void requestDoorClose();
void updateDoor(unsigned long now);
