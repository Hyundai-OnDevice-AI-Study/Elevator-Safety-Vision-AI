#include "SafetyControl.h"
#include "Config.h"
#include "ElevatorState.h"
#include "FloorSensor.h"
#include "MotorControl.h"
#include "RescueControl.h"
#include "SerialComm.h"


bool piOK() {
    return HW_TEST_MODE || piAlive;
}

const char *departBlockReason() {

    if (es)                           return "es";
    if (fault)                        return "fault";
    if (!hardwareReady)               return "hardware";
    if (!piOK())                      return "no_pi";
    if (piState == PiState::DANGER)   return "st_danger";
    if (isRescuing())                 return "rescuing";
    if (isMoving())                   return "moving";
    if (!positionValid)               return "position";
    if (!atFloor || !markerNow())     return "not_at_floor";
    if (doorState != DoorState::CLOSED) return "door";

    return nullptr;
}

void enterFault(const char *reason) {

    bool wasMoving = isMoving();

    stopMotor();

    if (wasMoving) positionValid = false;

    if (isRescuing()) {
        setRescue(RescueState::IDLE);
        sendKind("rescue", "failed");
    }

    if (!fault) {
        fault = true;
        sendKind("fault", reason);
    } else {
        logLine("fault again: %s", reason);
    }
}

void updateSafety(unsigned long now) {

    // DANGER while moving on a normal trip -> emergency stop.
    // Ignored while es is latched / rescue is running.
    if (piState == PiState::DANGER) {
        if (isNormalTrip() && !es) {
            emergencyStop(now);
        }
        return;
    }

    // WARNING while moving -> rest of this trip at WARNING_SPEED.
    if (piState == PiState::WARNING && isNormalTrip() && !slowTrip) {

        slowTrip = true;

        int dir = motionState == MotionState::UP ? 1 : -1;

        beginRamp(dir * WARNING_SPEED, now);

        logLine("slow down");
    }

    // st left danger -> emergency reset (after the rescue has finished).
    if (es && !isRescuing()) {

        es = false;

        if (doorState == DoorState::OPEN) {
            doorStateSince = now;      // close after the normal hold time
        }

        logLine("emergency reset");
    }
}

void checkTimeout(unsigned long now) {

    // Pi heartbeat (PROTOCOL 5)
    // Stopped: departures blocked. Moving: this trip is finished normally.
    // es latch is kept while the Pi is away.
    if (piAlive && now - lastPiHb >= PI_TIMEOUT_MS) {

        piAlive = false;

        logLine("pi lost: departures blocked");
    }

    // Normal / slowed trip
    if (isNormalTrip()) {

        unsigned long limit = slowTrip ? TRIP_TIMEOUT_MS * 2 : TRIP_TIMEOUT_MS;

        if (now - motionStart >= limit) {
            enterFault("motor_timeout");
        }
    }
}

const char *setFloorBlockReason(int floor) {

    if (floor < MIN_FLOOR || floor > MAX_FLOOR) return "range";
    if (isMoving())                             return "moving";
    if (isRescuing())                           return "rescuing";
    if (!prefsReady)                            return "nvs";
    if (!markerNow())                           return "not_at_marker";

    return nullptr;
}

const char *resetBlockReason() {

    if (isMoving())                     return "moving";
    if (isRescuing())                   return "rescuing";
    if (piState == PiState::DANGER)     return "st_danger";
    if (!hardwareReady)                 return "hardware";

    // A fault may only be cleared with a known position.
    if (fault && !(positionValid && markerNow())) return "position(set_floor first)";

    return nullptr;
}
