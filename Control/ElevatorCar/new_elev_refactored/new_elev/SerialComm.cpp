#include "SerialComm.h"
#include "Config.h"
#include "ElevatorState.h"
#include "FloorStorage.h"
#include "SafetyControl.h"
#include <stdarg.h>
#include <stdio.h>
#include <string.h>


void sendJSON(JsonDocument &doc) {

    char buf[160];

    size_t n = serializeJson(doc, buf, sizeof(buf));

    if (n == 0 || n >= sizeof(buf) - 1) {
        Serial.println("# tx too long");
        return;
    }

    Serial.println(buf);
}

void sendKind(const char *kind, const char *value) {

    JsonDocument doc;

    doc["kind"] = kind;
    doc["value"] = value;

    sendJSON(doc);
}

void logLine(const char *fmt, ...) {

    char buf[120];

    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    Serial.print("# ");
    Serial.println(buf);
}

void sendHeartbeat() {

    JsonDocument doc;

    hbCount = hbCount % 65535 + 1;

    doc["hb"] = hbCount;
    doc["fl"] = currentFloor;
    // doc["adc"] = analogRead()
    sendJSON(doc);
}

void updateHeartbeat(unsigned long now) {

    if (now - lastHbTx >= HB_PERIOD_MS) {
        lastHbTx = now;
        sendHeartbeat();
    }
}

const char *doorValue() {

    switch (doorState) {
        case DoorState::OPEN:    return "open";
        case DoorState::CLOSING: return "closing";
        case DoorState::CLOSED:  return "closed";
        default:                 return nullptr;     // OPENING: keep last report
    }
}

const char *carValue() {

    return motionState == MotionState::STOPPED ? "stopped" : "moving";
}

void reportDoor() {

    const char *v = doorValue();

    if (v == nullptr || !strcmp(v, reportedDoor)) return;

    reportedDoor = v;
    sendKind("door", v);
}

void reportCar() {

    const char *v = carValue();

    if (!strcmp(v, reportedCar)) return;

    reportedCar = v;
    sendKind("car", v);
}

void resendState() {

    reportedDoor = "";
    reportedCar = "";

    // Door OPENING is not reported; "open" follows when it is fully open.
    reportDoor();
    reportCar();
}

void handleCommand(JsonDocument &doc, unsigned long now) {

    const char *cmd = doc["cmd"];

    // ----------------------------------------------
    // set_floor
    // ----------------------------------------------

    if (!strcmp(cmd, "set_floor")) {

        if (!doc["fl"].is<int>()) {
            logLine("set_floor rejected: bad_fl");
            return;
        }

        int floor = doc["fl"].as<int>();

        const char *why = setFloorBlockReason(floor);

        if (why != nullptr) {
            logLine("set_floor rejected: %s", why);
            return;
        }

        if (!saveFloor(floor)) {
            logLine("set_floor rejected: nvs_save");
            return;
        }

        currentFloor = floor;
        targetFloor = floor;
        startFloor = floor;

        atFloor = true;
        positionValid = true;

        logLine("set_floor ok fl=%d", floor);

        sendHeartbeat();               // fl updated right away
        return;
    }

    // ----------------------------------------------
    // reset
    // ----------------------------------------------

    if (!strcmp(cmd, "reset")) {

        const char *why = resetBlockReason();

        if (why != nullptr) {
            logLine("reset rejected: %s", why);
            return;
        }

        bool hadFault = fault;
        bool hadEs = es;

        es = false;
        fault = false;
        slowTrip = false;

        setRescue(RescueState::IDLE);

        targetFloor = currentFloor;
        startFloor = currentFloor;
        lastDir = 0;
        rescueDir = 0;
        rescueFirstFloor = false;

        if (doorState == DoorState::OPEN) {
            doorStateSince = now;      // close after the normal hold time
        }

        if (hadFault) sendKind("fault", "clear");

        logLine("reset ok (es=%d fault=%d) fl=%d", hadEs ? 1 : 0, hadFault ? 1 : 0, currentFloor);
        return;
    }

    logLine("unknown cmd");
}

void handleLine(char *line, unsigned long now) {

    JsonDocument doc;

    if (deserializeJson(doc, line)) {
        logLine("bad line");
        return;
    }

    if (doc["cmd"].is<const char *>()) {
        handleCommand(doc, now);
        return;
    }

    if (!doc["hb"].is<long>()) {
        logLine("unknown line");
        return;
    }

    lastPiHb = now;

    if (!piAlive) {
        piAlive = true;
        logLine("pi back");
        resendState();
    }

    // A heartbeat without st only keeps the link alive.
    // Never treat a missing st as "normal" (that would release es).
    if (!doc["st"].is<const char *>()) return;

    const char *st = doc["st"];

    if (!strcmp(st, "normal")) {
        piState = PiState::NORMAL;
    } else if (!strcmp(st, "warning")) {
        piState = PiState::WARNING;
    } else if (!strcmp(st, "danger")) {
        piState = PiState::DANGER;
    } else {
        logLine("bad st");
        return;
    }

    // React in the same loop pass (PROTOCOL 4: danger -> motor 0 <= 20 ms).
    updateSafety(now);
}

void serviceSerial() {

    int budget = 256;

    while (Serial.available() && budget-- > 0) {

        char c = Serial.read();

        if (c == '\n' || c == '\r') {

            if (!discardLine && rxLen > 0) {
                rxBuf[rxLen] = '\0';
                handleLine(rxBuf, millis());
            }

            rxLen = 0;
            discardLine = false;

        } else if (!discardLine) {

            if (rxLen < sizeof(rxBuf) - 1) {
                rxBuf[rxLen++] = c;
            } else {
                rxLen = 0;
                discardLine = true;
                logLine("line too long");
            }
        }
    }
}
