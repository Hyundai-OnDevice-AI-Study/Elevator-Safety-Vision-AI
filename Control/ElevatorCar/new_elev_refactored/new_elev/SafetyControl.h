#pragma once
#include <Arduino.h>

bool piOK();
const char *departBlockReason();
void enterFault(const char *reason);
void updateSafety(unsigned long now);
void checkTimeout(unsigned long now);
const char *setFloorBlockReason(int floor);
const char *resetBlockReason();
