#pragma once
#include <Arduino.h>
void rescue_fail(const char *reason);
void do_rescue();
bool handle_rescue_hold();
