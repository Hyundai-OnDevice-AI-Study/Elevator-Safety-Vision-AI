// ==================================================
// Miniature elevator car firmware (ESP32)
// Serial protocol: Control/PROTOCOL.md v0.2 (PROTO_VERSION 2)
//
//   Pi -> ESP32 : {"hb":n,"st":"normal|warning|danger"}   every 200 ms
//   ESP32 -> Pi : {"hello":1,"fw":"car-0.8.1","proto":2}  once at boot
//                 {"hb":n,"fl":2}                         every 200 ms
//                 {"kind":"door","value":"open|closing|closed"}
//                 {"kind":"car","value":"moving|stopped"}
//                 {"kind":"fault","value":"<snake_case>"}
//                 {"kind":"rescue","value":"start|done|failed"}
//                 # ...                                   debug lines (Pi ignores)
//
//   Operator commands (extension, see section 23):
//                 {"cmd":"set_floor","fl":3}   {"cmd":"reset"}
//
//   No seq / ack. st is repeated in every heartbeat, so a lost line is
//   corrected by the next one. ESP32 reacts to the st LEVEL:
//     danger  + moving  -> motor 0, es latch, rescue start,
//                          return to departure floor, open door, rescue done
//     warning + moving  -> finish this trip at WARNING_SPEED
//     danger -> other   -> emergency reset (es released, door closes normally)
// ==================================================

#include "Config.h"
#include "ElevatorState.h"
#include "MotorControl.h"
#include "DoorControl.h"
#include "FloorSensor.h"
#include "SerialComm.h"
#include "SafetyControl.h"
#include "RescueControl.h"
#include "ButtonControl.h"
#include "FloorStorage.h"

void setup() {

    Serial.begin(115200);

    pinMode(PIN_SELECT, INPUT);
    pinMode(PIN_EXECUTE, INPUT);

    bool pwmOK = true;

    pwmOK &= ledcAttach(MOTOR1_POS, MOTOR_FREQ, BITS);
    pwmOK &= ledcAttach(MOTOR1_NEG, MOTOR_FREQ, BITS);
    pwmOK &= ledcAttach(PIN_SERVO, SERVO_FREQ, BITS);

    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    
    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC, ADC_11db);

    prefsReady = prefs.begin("elevator", false);

    if (prefsReady) {
        currentFloor = prefs.getInt("floor", MIN_FLOOR);
    }

    currentFloor = constrain(currentFloor, MIN_FLOOR, MAX_FLOOR);
    targetFloor = currentFloor;
    startFloor = currentFloor;

    atFloor = markerNow();

    // The stored floor is trusted only if the car sits on a floor marker.
    positionValid = prefsReady && atFloor;

    hardwareReady = pwmOK && prefsReady;

    if (hardwareReady) servo_write_deg(CLOSE_ANGLE);

    doorState = DoorState::CLOSING;
    doorStateSince = millis();

    selectButton.raw = digitalRead(PIN_SELECT) == HIGH;
    selectButton.stable = selectButton.raw;
    executeButton.raw = digitalRead(PIN_EXECUTE) == HIGH;
    executeButton.stable = executeButton.raw;

    lastPiHb = millis();

    // ----------------------------------------------
    // Boot lines: hello -> door / car -> fault (if any)
    // ----------------------------------------------

    JsonDocument hello;

    hello["hello"] = 1;
    hello["fw"] = FW_VERSION;
    hello["proto"] = PROTO_VERSION;

    sendJSON(hello);

    resendState();

    logLine("fl=%d atFloor=%d mode=%s", currentFloor, atFloor ? 1 : 0,
            HW_TEST_MODE ? "hw_test" : "pi");

    if (!hardwareReady) {
        enterFault("hardware_init");
    } else if (!positionValid) {
        enterFault("position_unknown");
    }

    sendHeartbeat();
    lastHbTx = millis();
}

void loop() {

    serviceSerial();                   // st handled immediately inside

    unsigned long now = millis();

    checkTimeout(now);
    updateFloorSensor(now);

    updateSafety(now);
    updateRescue(now);
    updateDoor(now);

    updateButtons(now);

    updateMotor(now);

    updateHeartbeat(now);
}
