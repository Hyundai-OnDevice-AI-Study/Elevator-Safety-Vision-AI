#pragma once
#include <Arduino.h>

struct Button {
    int pin;
    bool raw;
    bool stable;
    unsigned long changedAt;
};

extern Button selectButton;
extern Button executeButton;

bool buttonPressed(Button &button, unsigned long now);
void updateButtons(unsigned long now);
