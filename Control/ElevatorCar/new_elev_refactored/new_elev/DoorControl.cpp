#include "DoorControl.h"
#include "Config.h"
#include "ElevatorState.h"
#include "FloorSensor.h"


void servo_write_deg(int deg) {

    deg = constrain(deg, 0, 180);

    int duty = (int)(deg * 99.0 / 180 + 25);

    ledcWrite(PIN_SERVO, duty);
}

bool canOpenDoor() {

    return !isMoving()
        && positionValid
        && atFloor
        && hardwareReady
        && markerNow();
}

void requestDoorOpen() {

    if (!canOpenDoor()) return;

    if (doorState == DoorState::OPEN || doorState == DoorState::OPENING) return;

    servo_write_deg(OPEN_ANGLE);

    setDoor(DoorState::OPENING);
}

void requestDoorClose() {

    // es latch: keep the door open until the emergency reset.
    if (es || fault || isMoving()) return;

    if (doorState != DoorState::OPEN) return;

    servo_write_deg(CLOSE_ANGLE);

    setDoor(DoorState::CLOSING);
}

void updateDoor(unsigned long now) {

    switch (doorState) {

        case DoorState::OPENING:

            if (now - doorStateSince >= DOOR_OPEN_MS) {
                setDoor(DoorState::OPEN);
            }
            break;

        case DoorState::OPEN:

            // PROTOCOL 5: automatic door close continues without the Pi.
            if (now - doorStateSince >= DOOR_HOLD_MS) {
                requestDoorClose();
            }
            break;

        case DoorState::CLOSING:

            if ((es || fault) && canOpenDoor()) {
                servo_write_deg(OPEN_ANGLE);
                setDoor(DoorState::OPENING);
                break;
            }

            if (now - doorStateSince >= DOOR_CLOSE_MS) {
                setDoor(DoorState::CLOSED);
            }
            break;

        case DoorState::CLOSED:
            break;
    }
}
