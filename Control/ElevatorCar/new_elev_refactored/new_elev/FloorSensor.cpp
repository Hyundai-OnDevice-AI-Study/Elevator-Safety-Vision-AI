#include "FloorSensor.h"
#include "Config.h"
#include "DoorControl.h"
#include "ElevatorState.h"
#include "FloorStorage.h"
#include "MotorControl.h"
#include "SafetyControl.h"
#include "SerialComm.h"


bool markerNow() {
    return analogRead(PIN_ADC) < FLOOR_THRESHOLD;
}

void updateFloorSensor(unsigned long now) {

    if (now - lastAdcSample < ADC_SAMPLE_MS) return;

    lastAdcSample = now;

    int adc = analogRead(PIN_ADC);

    bool prevAtFloor = atFloor;

    if (adc < FLOOR_THRESHOLD) {
        atFloor = true;
    } else if (adc >= FLOOR_RELEASE) {
        atFloor = false;
    }

    // Count a floor only on the rising edge while moving.
    if (prevAtFloor || !atFloor) return;

    if (!isMoving()) return;

    int dir = motionState == MotionState::UP ? 1 : -1;

    bool rescuing = rescueState == RescueState::RETURNING;

    int nextFloor = currentFloor;

    if (rescuing && rescueFirstFloor) {
        rescueFirstFloor = false;
    } else {
        nextFloor += dir;
    }

    if (nextFloor < MIN_FLOOR || nextFloor > MAX_FLOOR) {
        positionValid = false;
        enterFault("floor_out_of_range");
        return;
    }

    currentFloor = nextFloor;

    bool arrived = rescuing
        ? currentFloor == startFloor
        : currentFloor == targetFloor;

    // Stop before the NVS write.
    if (arrived) stopMotor();

    if (!saveFloor(currentFloor)) {
        positionValid = false;
        enterFault("floor_save_failed");
        return;
    }

    logLine("floor %d", currentFloor);

    if (arrived) requestDoorOpen();
}
