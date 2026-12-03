#pragma once
#include <Arduino.h>

enum class PiState {         // st received from the Pi
    NORMAL,
    WARNING,
    DANGER
};

enum class MotionState {
    STOPPED,
    UP,
    DOWN
};

enum class DoorState {
    CLOSED,
    OPENING,                 // not reported (PROTOCOL: open = fully open)
    OPEN,
    CLOSING
};

enum class RescueState {
    IDLE,
    WAITING,                 // stopped, waiting RESCUE_WAIT_MS
    RETURNING                // moving back / opening the door at the departure floor
};

enum class RampState {
    IDLE,
    RUNNING
};

extern PiState piState;
extern MotionState motionState;
extern DoorState doorState;
extern RescueState rescueState;
extern RampState rampState;
extern int currentFloor;
extern int targetFloor;
extern int startFloor;
extern int lastDir;
extern int rescueDir;
extern int currentSpeed;
extern int targetSpeed;
extern int rampStartSpeed;
extern bool es;
extern bool fault;
extern bool slowTrip;
extern bool piAlive;
extern bool positionValid;
extern bool atFloor;
extern bool rescueFirstFloor;
extern bool hardwareReady;
extern bool prefsReady;
extern unsigned long lastPiHb;
extern unsigned long lastHbTx;
extern unsigned long motionStart;
extern unsigned long rescueStateSince;
extern unsigned long doorStateSince;
extern unsigned long rampStart;
extern unsigned long lastAdcSample;
extern unsigned int hbCount;
extern char rxBuf[256];
extern size_t rxLen;
extern bool discardLine;
extern const char *reportedDoor;
extern const char *reportedCar;

bool isMoving();
bool isRescuing();
bool isNormalTrip();
void setMotion(MotionState state);
void setDoor(DoorState state);
void setRescue(RescueState state);
