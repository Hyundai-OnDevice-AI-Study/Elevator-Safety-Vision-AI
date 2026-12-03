#include "ButtonControl.h"
#include "Config.h"
#include "DoorControl.h"
#include "ElevatorState.h"
#include "MotorControl.h"
#include "SafetyControl.h"
#include "SerialComm.h"

Button selectButton = { PIN_SELECT, false, false, 0 };
Button executeButton = { PIN_EXECUTE, false, false, 0 };


bool buttonPressed(Button &button, unsigned long now) {

    bool raw = digitalRead(button.pin) == HIGH;

    if (raw != button.raw) {
        button.raw = raw;
        button.changedAt = now;
    }

    if (raw != button.stable && now - button.changedAt >= BUTTON_DEBOUNCE_MS) {
        button.stable = raw;
        return button.stable;
    }

    return false;
}

void updateButtons(unsigned long now) {

    bool selectPressed = buttonPressed(selectButton, now);
    bool executePressed = buttonPressed(executeButton, now);

    if (isMoving() || isRescuing() || es || fault) {
        if (selectPressed || executePressed) logLine("button ignored");
        return;
    }

    if (selectPressed) {

        targetFloor++;

        if (targetFloor > MAX_FLOOR) targetFloor = MIN_FLOOR;

        logLine("target %d", targetFloor);
    }

    if (!executePressed) return;

    if (targetFloor == currentFloor) {
        requestDoorOpen();
        return;
    }

    const char *why = departBlockReason();

    if (why != nullptr) {
        logLine("departure blocked: %s", why);
        return;
    }

    startMovement(targetFloor > currentFloor ? 1 : -1, now);
}
