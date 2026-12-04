#include "RescueControl.h"
#include "Config.h"
#include "DoorControl.h"
#include "ElevatorState.h"
#include "MotorControl.h"
#include "SafetyControl.h"
#include "SerialComm.h"


void emergencyStop(unsigned long now) {

    int adc = analogRead(PIN_ADC);

    // Stored marker state and the current ADC reading disagree,
    // or the reading is inside the hysteresis band.
    bool markerMismatch =
        (atFloor && adc >= FLOOR_RELEASE)
        || (!atFloor && adc < FLOOR_THRESHOLD);

    bool markerAmbiguous =
        adc >= FLOOR_THRESHOLD && adc < FLOOR_RELEASE;

    stopMotor();                       // reports car stopped

    es = true;

    logLine("EMERGENCY STOP fl=%d start=%d adc=%d", currentFloor, startFloor, adc);

    sendKind("rescue", "start");
    setRescue(RescueState::WAITING);

    if (markerMismatch || markerAmbiguous) {
        positionValid = false;
        enterFault("uncertain_position");
        return;
    }

    if (fault || !positionValid) {
        enterFault("rescue_not_ready");
        return;
    }
}

void finishRescue() {

    setRescue(RescueState::IDLE);
    sendKind("rescue", "done");
}

void updateRescue(unsigned long now) {

    // ----------------------------------------------
    // WAITING
    // ----------------------------------------------

    if (rescueState == RescueState::WAITING) {

        if (fault || !positionValid) {
            enterFault("rescue_not_allowed");
            return;
        }

        if (now - rescueStateSince < RESCUE_WAIT_MS) return;

        // Still on the departure floor marker: only open the door.
        if (atFloor && currentFloor == startFloor) {

            if (!canOpenDoor()) {
                enterFault("invalid_door_position");
                return;
            }

            setRescue(RescueState::RETURNING);
            requestDoorOpen();
            return;
        }

        if (doorState != DoorState::CLOSED) {
            enterFault("door_not_closed");
            return;
        }

        if (currentFloor > startFloor) {
            rescueDir = -1;
        } else if (currentFloor < startFloor) {
            rescueDir = 1;
        } else {
            rescueDir = -lastDir;      // between startFloor and the next floor
        }

        if (rescueDir != 1 && rescueDir != -1) {
            enterFault("unknown_direction");
            return;
        }

        // Between floors: the first marker met while reversing is
        // currentFloor itself (last marker passed), so it is not counted.
        rescueFirstFloor = !atFloor;

        currentSpeed = rescueDir * RESCUE_SPEED;
        targetSpeed = currentSpeed;
        rampStartSpeed = currentSpeed;
        rampState = RampState::IDLE;

        setRescue(RescueState::RETURNING);

        setMotion(rescueDir > 0 ? MotionState::UP : MotionState::DOWN);

        logLine("rescue return %d -> %d", currentFloor, startFloor);
        return;
    }

    // ----------------------------------------------
    // RETURNING
    // ----------------------------------------------

    if (rescueState != RescueState::RETURNING) return;

    if (fault || !positionValid) {
        enterFault("rescue_interrupted");
        return;
    }

    if (now - rescueStateSince >= RESCUE_TIMEOUT_MS) {
        enterFault("rescue_timeout");
        return;
    }

    if (isMoving()) return;

    if (!atFloor || currentFloor != startFloor) {
        enterFault("invalid_rescue_position");
        return;
    }

    requestDoorOpen();

    if (doorState == DoorState::OPEN) {
        finishRescue();
    }
}
