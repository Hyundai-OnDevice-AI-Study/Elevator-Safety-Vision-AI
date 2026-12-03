#include "ElevatorState.h"
#include "Config.h"
#include "SerialComm.h"

PiState piState = PiState::NORMAL;
MotionState motionState = MotionState::STOPPED;
DoorState doorState = DoorState::CLOSING;
RescueState rescueState = RescueState::IDLE;
RampState rampState = RampState::IDLE;

// ==================================================
// 4. Global Variables
// ==================================================

int currentFloor = 1;
int targetFloor = 1;
int startFloor = 1;          // departure floor of the current / last trip

int lastDir = 0;
int rescueDir = 0;

int currentSpeed = 0;
int targetSpeed = 0;
int rampStartSpeed = 0;

bool es = false;             // emergency stop latch (released when st leaves danger)
bool fault = false;          // latched until reboot
bool slowTrip = false;       // this trip continues at WARNING_SPEED

bool piAlive = false;

bool positionValid = false;
bool atFloor = false;
bool rescueFirstFloor = false;

bool hardwareReady = false;
bool prefsReady = false;

unsigned long lastPiHb = 0;
unsigned long lastHbTx = 0;

unsigned long motionStart = 0;
unsigned long rescueStateSince = 0;
unsigned long doorStateSince = 0;
unsigned long rampStart = 0;
unsigned long lastAdcSample = 0;

unsigned int hbCount = 0;

char rxBuf[256];
size_t rxLen = 0;
bool discardLine = false;

// Last values reported to the Pi (resent when the Pi comes back)
const char *reportedDoor = "";
const char *reportedCar = "";


bool isMoving() {
    return motionState != MotionState::STOPPED;
}

bool isRescuing() {
    return rescueState != RescueState::IDLE;
}

bool isNormalTrip() {
    return isMoving() && !isRescuing();
}

void setMotion(MotionState state) {

    if (motionState == state) return;

    motionState = state;

    reportCar();
}

void setDoor(DoorState state) {

    if (doorState == state) return;

    doorState = state;
    doorStateSince = millis();

    reportDoor();
}

void setRescue(RescueState state) {

    rescueState = state;
    rescueStateSince = millis();
}
