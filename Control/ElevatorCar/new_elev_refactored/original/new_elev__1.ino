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

#include <Arduino.h>
#include <ArduinoJson.h>
#include <Preferences.h>

Preferences prefs;

const char *FW_VERSION = "car-0.8.1";
const int PROTO_VERSION = 2;

// true : bench test without the Pi (buttons work even if no Pi heartbeat).
// false: departures are blocked while the Pi heartbeat is missing (PROTOCOL 5).
const bool HW_TEST_MODE = false;

// ==================================================
// 1. Pins
// ==================================================

const int MOTOR1_POS = 13;
const int MOTOR1_NEG = 16;
const int MOTOR2_POS = 14;
const int MOTOR2_NEG = 17;

const int PIN_SERVO = 18;
const int PIN_SELECT = 35;
const int PIN_EXECUTE = 34;
const int PIN_ADC = 32;

const int MOTOR_FREQ = 500;
const int SERVO_FREQ = 50;
const int BITS = 10;
const int MAX_DUTY = 1023;

// ==================================================
// 2. Elevator Configuration
// ==================================================

const int MIN_FLOOR = 1;
const int MAX_FLOOR = 3;

const int FLOOR_THRESHOLD = 200; // adc < this  : on a floor marker
const int FLOOR_RELEASE = 250;   // adc >= this : left the marker

const int NORMAL_SPEED = 700;
const int WARNING_SPEED = 400; // PROTOCOL "SLOW_SPEED"
const int RESCUE_SPEED = 500;

const int OPEN_ANGLE = 178;
const int CLOSE_ANGLE = 2;

const unsigned long RAMP_MS = 900;

const unsigned long DOOR_OPEN_MS = 500;
const unsigned long DOOR_CLOSE_MS = 500;
const unsigned long DOOR_HOLD_MS = 2000;

const unsigned long TRIP_TIMEOUT_MS = 15000; // doubled for a slowed trip
const unsigned long RESCUE_TIMEOUT_MS = 15000;
const unsigned long RESCUE_WAIT_MS = 500; // pause after the stop before reversing

const unsigned long HB_PERIOD_MS = 200;
const unsigned long PI_TIMEOUT_MS = 600;

const unsigned long BUTTON_DEBOUNCE_MS = 50;
const unsigned long ADC_SAMPLE_MS = 10;

// ==================================================
// 3. State Definitions
// ==================================================

enum class PiState
{ // st received from the Pi
    NORMAL,
    WARNING,
    DANGER
};

enum class MotionState
{
    STOPPED,
    UP,
    DOWN
};

enum class DoorState
{
    CLOSED,
    OPENING, // not reported (PROTOCOL: open = fully open)
    OPEN,
    CLOSING
};

enum class RescueState
{
    IDLE,
    WAITING,  // stopped, waiting RESCUE_WAIT_MS
    RETURNING // moving back / opening the door at the departure floor
};

enum class RampState
{
    IDLE,
    RUNNING
};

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
int startFloor = 1; // departure floor of the current / last trip

int lastDir = 0;
int rescueDir = 0;

int currentSpeed = 0;
int targetSpeed = 0;
int rampStartSpeed = 0;

bool es = false;       // emergency stop latch (released when st leaves danger)
bool fault = false;    // latched until reboot
bool slowTrip = false; // this trip continues at WARNING_SPEED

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

// ==================================================
// 5. Button Structure
// ==================================================

struct Button
{
    int pin;
    bool raw;
    bool stable;
    unsigned long changedAt;
};

Button selectButton = {PIN_SELECT, false, false, 0};
Button executeButton = {PIN_EXECUTE, false, false, 0};

// ==================================================
// 6. Serial Output
// ==================================================

void sendJSON(JsonDocument &doc)
{

    char buf[160];

    size_t n = serializeJson(doc, buf, sizeof(buf));

    if (n == 0 || n >= sizeof(buf) - 1)
    {
        Serial.println("# tx too long");
        return;
    }

    Serial.println(buf);
}

void sendKind(const char *kind, const char *value)
{

    JsonDocument doc;

    doc["kind"] = kind;
    doc["value"] = value;

    sendJSON(doc);
}

// Debug line. Always starts with '#'.
void logLine(const char *fmt, ...)
{

    char buf[120];

    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);

    Serial.print("# ");
    Serial.println(buf);
}

void sendHeartbeat()
{

    JsonDocument doc;

    hbCount = hbCount % 65535 + 1;

    doc["hb"] = hbCount;
    doc["fl"] = currentFloor;
    // doc["adc"] = analogRead()
    sendJSON(doc);
}

void updateHeartbeat(unsigned long now)
{

    if (now - lastHbTx >= HB_PERIOD_MS)
    {
        lastHbTx = now;
        sendHeartbeat();
    }
}

// ==================================================
// 7. State Reporting
// ==================================================

const char *doorValue()
{

    switch (doorState)
    {
    case DoorState::OPEN:
        return "open";
    case DoorState::CLOSING:
        return "closing";
    case DoorState::CLOSED:
        return "closed";
    default:
        return nullptr; // OPENING: keep last report
    }
}

const char *carValue()
{

    return motionState == MotionState::STOPPED ? "stopped" : "moving";
}

void reportDoor()
{

    const char *v = doorValue();

    if (v == nullptr || !strcmp(v, reportedDoor))
        return;

    reportedDoor = v;
    sendKind("door", v);
}

void reportCar()
{

    const char *v = carValue();

    if (!strcmp(v, reportedCar))
        return;

    reportedCar = v;
    sendKind("car", v);
}

// Boot / Pi reconnect: send the current door and car again.
void resendState()
{

    reportedDoor = "";
    reportedCar = "";

    // Door OPENING is not reported; "open" follows when it is fully open.
    reportDoor();
    reportCar();
}

// ==================================================
// 8. State Condition Functions
// ==================================================

bool isMoving()
{
    return motionState != MotionState::STOPPED;
}

bool isRescuing()
{
    return rescueState != RescueState::IDLE;
}

bool isNormalTrip()
{
    return isMoving() && !isRescuing();
}

bool piOK()
{
    return HW_TEST_MODE || piAlive;
}

bool markerNow()
{
    return analogRead(PIN_ADC) < FLOOR_THRESHOLD;
}

// nullptr if a departure is allowed, otherwise the reason (debug only).
const char *departBlockReason()
{

    if (es)
        return "es";
    if (fault)
        return "fault";
    if (!hardwareReady)
        return "hardware";
    if (!piOK())
        return "no_pi";
    if (piState == PiState::DANGER)
        return "st_danger";
    if (isRescuing())
        return "rescuing";
    if (isMoving())
        return "moving";
    if (!positionValid)
        return "position";
    if (!atFloor || !markerNow())
        return "not_at_floor";
    if (doorState != DoorState::CLOSED)
        return "door";

    return nullptr;
}

// ==================================================
// 9. State Transition Functions
// ==================================================

void setMotion(MotionState state)
{

    if (motionState == state)
        return;

    motionState = state;

    reportCar();
}

void setDoor(DoorState state)
{

    if (doorState == state)
        return;

    doorState = state;
    doorStateSince = millis();

    reportDoor();
}

void setRescue(RescueState state)
{

    rescueState = state;
    rescueStateSince = millis();
}

// ==================================================
// 10. NVS Floor Storage
// ==================================================

bool saveFloor(int floor)
{

    if (!prefsReady)
        return false;

    return prefs.putInt("floor", floor) > 0;
}

// ==================================================
// 11. Motor / Servo Hardware Control
// ==================================================

void control_motor(int positive, int negative, int speed)
{

    speed = constrain(speed, -MAX_DUTY, MAX_DUTY);

    if (speed >= 0)
    {
        ledcWrite(negative, 0);
        ledcWrite(positive, speed);
    }
    else
    {
        ledcWrite(positive, 0);
        ledcWrite(negative, -speed);
    }
}

void servo_write_deg(int deg)
{

    deg = constrain(deg, 0, 180);

    int duty = (int)(deg * 99.0 / 180 + 25);

    ledcWrite(PIN_SERVO, duty);
}

void stopMotor()
{

    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    control_motor(MOTOR2_POS, MOTOR2_NEG, 0);

    currentSpeed = 0;
    targetSpeed = 0;
    rampStartSpeed = 0;
    rampState = RampState::IDLE;

    slowTrip = false;

    setMotion(MotionState::STOPPED);
}

// ==================================================
// 12. Door Control
// ==================================================

bool canOpenDoor()
{

    return !isMoving() && positionValid && atFloor && hardwareReady && markerNow();
}

void requestDoorOpen()
{

    if (!canOpenDoor())
        return;

    if (doorState == DoorState::OPEN || doorState == DoorState::OPENING)
        return;

    servo_write_deg(OPEN_ANGLE);

    setDoor(DoorState::OPENING);
}

void requestDoorClose()
{

    // es latch: keep the door open until the emergency reset.
    if (es || fault || isMoving())
        return;

    if (doorState != DoorState::OPEN)
        return;

    servo_write_deg(CLOSE_ANGLE);

    setDoor(DoorState::CLOSING);
}

void updateDoor(unsigned long now)
{

    switch (doorState)
    {

    case DoorState::OPENING:

        if (now - doorStateSince >= DOOR_OPEN_MS)
        {
            setDoor(DoorState::OPEN);
        }
        break;

    case DoorState::OPEN:

        // PROTOCOL 5: automatic door close continues without the Pi.
        if (now - doorStateSince >= DOOR_HOLD_MS)
        {
            requestDoorClose();
        }
        break;

    case DoorState::CLOSING:

        if ((es || fault) && canOpenDoor())
        {
            servo_write_deg(OPEN_ANGLE);
            setDoor(DoorState::OPENING);
            break;
        }

        if (now - doorStateSince >= DOOR_CLOSE_MS)
        {
            setDoor(DoorState::CLOSED);
        }
        break;

    case DoorState::CLOSED:
        break;
    }
}

// ==================================================
// 13. Fault Handling
// ==================================================

void enterFault(const char *reason)
{

    bool wasMoving = isMoving();

    stopMotor();

    if (wasMoving)
        positionValid = false;

    if (isRescuing())
    {
        setRescue(RescueState::IDLE);
        sendKind("rescue", "failed");
    }

    if (!fault)
    {
        fault = true;
        sendKind("fault", reason);
    }
    else
    {
        logLine("fault again: %s", reason);
    }
}

// ==================================================
// 14. PWM Ramp (warning slow-down)
// ==================================================

void beginRamp(int speed, unsigned long now)
{

    if (currentSpeed == speed)
    {
        targetSpeed = speed;
        rampState = RampState::IDLE;
        return;
    }

    rampStartSpeed = currentSpeed;
    targetSpeed = speed;
    rampStart = now;
    rampState = RampState::RUNNING;
}

void updateRamp(unsigned long now)
{

    if (rampState == RampState::IDLE)
        return;

    unsigned long elapsed = now - rampStart;

    if (elapsed >= RAMP_MS)
    {
        currentSpeed = targetSpeed;
        rampState = RampState::IDLE;
        logLine("ramp done pwm=%d", currentSpeed);
        return;
    }

    currentSpeed = rampStartSpeed + (int32_t)(targetSpeed - rampStartSpeed) * (int32_t)elapsed / (int32_t)RAMP_MS;
}

// ==================================================
// 15. Normal Movement
// ==================================================

void startMovement(int dir, unsigned long now)
{

    if (departBlockReason() != nullptr)
        return;

    if (dir != 1 && dir != -1)
        return;

    if (dir > 0 && currentFloor >= MAX_FLOOR)
        return;
    if (dir < 0 && currentFloor <= MIN_FLOOR)
        return;

    startFloor = currentFloor;
    lastDir = dir;
    motionStart = now;
    slowTrip = false;

    currentSpeed = dir * NORMAL_SPEED;
    targetSpeed = currentSpeed;
    rampStartSpeed = currentSpeed;
    rampState = RampState::IDLE;

    setMotion(dir > 0 ? MotionState::UP : MotionState::DOWN);

    logLine("depart %d -> %d", startFloor, targetFloor);
}

// ==================================================
// 16. Emergency Stop + Rescue Start
// ==================================================

void emergencyStop(unsigned long now)
{

    int adc = analogRead(PIN_ADC);

    // Stored marker state and the current ADC reading disagree,
    // or the reading is inside the hysteresis band.
    bool markerMismatch =
        (atFloor && adc >= FLOOR_RELEASE) || (!atFloor && adc < FLOOR_THRESHOLD);

    bool markerAmbiguous =
        adc >= FLOOR_THRESHOLD && adc < FLOOR_RELEASE;

    stopMotor(); // reports car stopped

    es = true;

    logLine("EMERGENCY STOP fl=%d start=%d adc=%d", currentFloor, startFloor, adc);
    delay(100);

    sendKind("rescue", "start");
    setRescue(RescueState::WAITING);

    if (markerMismatch || markerAmbiguous)
    {
        positionValid = false;
        enterFault("uncertain_position");
        return;
    }

    if (fault || !positionValid)
    {
        enterFault("rescue_not_ready");
        return;
    }
}

// ==================================================
// 17. Rescue State Machine
// ==================================================

void finishRescue()
{

    setRescue(RescueState::IDLE);
    sendKind("rescue", "done");
}

void updateRescue(unsigned long now)
{

    // ----------------------------------------------
    // WAITING
    // ----------------------------------------------

    if (rescueState == RescueState::WAITING)
    {

        if (fault || !positionValid)
        {
            enterFault("rescue_not_allowed");
            return;
        }

        if (now - rescueStateSince < RESCUE_WAIT_MS)
            return;

        // Still on the departure floor marker: only open the door.
        if (atFloor && currentFloor == startFloor)
        {

            if (!canOpenDoor())
            {
                enterFault("invalid_door_position");
                return;
            }

            setRescue(RescueState::RETURNING);
            requestDoorOpen();
            return;
        }

        if (doorState != DoorState::CLOSED)
        {
            enterFault("door_not_closed");
            return;
        }

        if (currentFloor > startFloor)
        {
            rescueDir = -1;
        }
        else if (currentFloor < startFloor)
        {
            rescueDir = 1;
        }
        else
        {
            rescueDir = -lastDir; // between startFloor and the next floor
        }

        if (rescueDir != 1 && rescueDir != -1)
        {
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

    if (rescueState != RescueState::RETURNING)
        return;

    if (fault || !positionValid)
    {
        enterFault("rescue_interrupted");
        return;
    }

    if (now - rescueStateSince >= RESCUE_TIMEOUT_MS)
    {
        enterFault("rescue_timeout");
        return;
    }

    if (isMoving())
        return;

    if (!atFloor || currentFloor != startFloor)
    {
        enterFault("invalid_rescue_position");
        return;
    }

    requestDoorOpen();

    if (doorState == DoorState::OPEN)
    {
        finishRescue();
    }
}

// ==================================================
// 18. Pi State (st) Handling — level based
// ==================================================

void updateSafety(unsigned long now)
{

    // DANGER while moving on a normal trip -> emergency stop.
    // Ignored while es is latched / rescue is running.
    if (piState == PiState::DANGER)
    {
        if (isNormalTrip() && !es)
        {
            emergencyStop(now);
        }
        return;
    }

    // WARNING while moving -> rest of this trip at WARNING_SPEED.
    if (piState == PiState::WARNING && isNormalTrip() && !slowTrip)
    {

        slowTrip = true;

        int dir = motionState == MotionState::UP ? 1 : -1;

        beginRamp(dir * WARNING_SPEED, now);
        logLine("slow down");
    }

    // st left danger -> emergency reset (after the rescue has finished).
    if (es && !isRescuing())
    {

        es = false;

        if (doorState == DoorState::OPEN)
        {
            doorStateSince = now; // close after the normal hold time
        }

        logLine("emergency reset");
    }
}

// ==================================================
// 19. Background Floor Sensor
// ==================================================

void updateFloorSensor(unsigned long now)
{

    if (now - lastAdcSample < ADC_SAMPLE_MS)
        return;

    lastAdcSample = now;

    int adc = analogRead(PIN_ADC);

    bool prevAtFloor = atFloor;

    if (adc < FLOOR_THRESHOLD)
    {
        atFloor = true;
    }
    else if (adc >= FLOOR_RELEASE)
    {
        atFloor = false;
    }

    // Count a floor only on the rising edge while moving.
    if (prevAtFloor || !atFloor)
        return;

    if (!isMoving())
        return;

    int dir = motionState == MotionState::UP ? 1 : -1;

    bool rescuing = rescueState == RescueState::RETURNING;

    int nextFloor = currentFloor;

    if (rescuing && rescueFirstFloor)
    {
        rescueFirstFloor = false;
    }
    else
    {
        nextFloor += dir;
    }

    if (nextFloor < MIN_FLOOR || nextFloor > MAX_FLOOR)
    {
        positionValid = false;
        enterFault("floor_out_of_range");
        return;
    }

    currentFloor = nextFloor;

    bool arrived = rescuing
                       ? currentFloor == startFloor
                       : currentFloor == targetFloor;

    // Stop before the NVS write.
    if (arrived)
        stopMotor();

    if (!saveFloor(currentFloor))
    {
        positionValid = false;
        enterFault("floor_save_failed");
        return;
    }

    logLine("floor %d", currentFloor);

    if (arrived)
        requestDoorOpen();
}

// ==================================================
// 20. Timeout Monitoring
// ==================================================

void checkTimeout(unsigned long now)
{

    // Pi heartbeat (PROTOCOL 5)
    // Stopped: departures blocked. Moving: this trip is finished normally.
    // es latch is kept while the Pi is away.
    if (piAlive && now - lastPiHb >= PI_TIMEOUT_MS)
    {

        piAlive = false;

        logLine("pi lost: departures blocked");
    }

    // Normal / slowed trip
    if (isNormalTrip())
    {

        unsigned long limit = slowTrip ? TRIP_TIMEOUT_MS * 2 : TRIP_TIMEOUT_MS;

        if (now - motionStart >= limit)
        {
            enterFault("motor_timeout");
        }
    }
}

// ==================================================
// 21. Motor Output Update
// ==================================================

void updateMotor(unsigned long now)
{

    if (!isMoving())
        return;

    bool rescuing = rescueState == RescueState::RETURNING;

    bool allowed =
        hardwareReady && positionValid && !fault && doorState == DoorState::CLOSED && (!es || rescuing);

    if (!allowed)
    {
        enterFault("motor_interlock");
        return;
    }

    updateRamp(now);

    control_motor(MOTOR1_POS, MOTOR1_NEG, currentSpeed);
}

// ==================================================
// 22. Buttons
// ==================================================

bool buttonPressed(Button &button, unsigned long now)
{

    bool raw = digitalRead(button.pin) == HIGH;

    if (raw != button.raw)
    {
        button.raw = raw;
        button.changedAt = now;
    }

    if (raw != button.stable && now - button.changedAt >= BUTTON_DEBOUNCE_MS)
    {
        button.stable = raw;
        return button.stable;
    }

    return false;
}

void updateButtons(unsigned long now)
{

    bool selectPressed = buttonPressed(selectButton, now);
    bool executePressed = buttonPressed(executeButton, now);

    if (isMoving() || isRescuing() || es || fault)
    {
        if (selectPressed || executePressed)
            logLine("button ignored");
        return;
    }

    if (selectPressed)
    {

        targetFloor++;

        if (targetFloor > MAX_FLOOR)
            targetFloor = MIN_FLOOR;

        logLine("target %d", targetFloor);
    }

    if (!executePressed)
        return;

    if (targetFloor == currentFloor)
    {
        requestDoorOpen();
        return;
    }

    const char *why = departBlockReason();

    if (why != nullptr)
    {
        logLine("departure blocked: %s", why);
        return;
    }

    startMovement(targetFloor > currentFloor ? 1 : -1, now);
}

// ==================================================
// 23. Operator Commands (extension of PROTOCOL v0.2)
//
//   {"cmd":"set_floor","fl":3}  tell the ESP32 which floor the car is on.
//                               Car must be stopped on a floor marker.
//   {"cmd":"reset"}             operator reset: release es and clear a fault.
//                               The Pi sends st=normal first.
//
//   No ack: the result comes back as a '#' line and in the heartbeat fl.
//   A cleared fault is reported as {"kind":"fault","value":"clear"}.
// ==================================================

const char *setFloorBlockReason(int floor)
{

    if (floor < MIN_FLOOR || floor > MAX_FLOOR)
        return "range";
    if (isMoving())
        return "moving";
    if (isRescuing())
        return "rescuing";
    if (!prefsReady)
        return "nvs";
    if (!markerNow())
        return "not_at_marker";

    return nullptr;
}

const char *resetBlockReason()
{

    if (isMoving())
        return "moving";
    if (isRescuing())
        return "rescuing";
    if (piState == PiState::DANGER)
        return "st_danger";
    if (!hardwareReady)
        return "hardware";

    // A fault may only be cleared with a known position.
    if (fault && !(positionValid && markerNow()))
        return "position(set_floor first)";

    return nullptr;
}

void handleCommand(JsonDocument &doc, unsigned long now)
{

    const char *cmd = doc["cmd"];

    // ----------------------------------------------
    // set_floor
    // ----------------------------------------------

    if (!strcmp(cmd, "set_floor"))
    {

        if (!doc["fl"].is<int>())
        {
            logLine("set_floor rejected: bad_fl");
            return;
        }

        int floor = doc["fl"].as<int>();

        const char *why = setFloorBlockReason(floor);

        if (why != nullptr)
        {
            logLine("set_floor rejected: %s", why);
            return;
        }

        if (!saveFloor(floor))
        {
            logLine("set_floor rejected: nvs_save");
            return;
        }

        currentFloor = floor;
        targetFloor = floor;
        startFloor = floor;

        atFloor = true;
        positionValid = true;

        logLine("set_floor ok fl=%d", floor);

        sendHeartbeat(); // fl updated right away
        return;
    }

    // ----------------------------------------------
    // reset
    // ----------------------------------------------

    if (!strcmp(cmd, "reset"))
    {

        const char *why = resetBlockReason();

        if (why != nullptr)
        {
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

        if (doorState == DoorState::OPEN)
        {
            doorStateSince = now; // close after the normal hold time
        }

        if (hadFault)
            sendKind("fault", "clear");

        logLine("reset ok (es=%d fault=%d) fl=%d", hadEs ? 1 : 0, hadFault ? 1 : 0, currentFloor);
        return;
    }

    logLine("unknown cmd");
}

// ==================================================
// 24. Pi Line Handler
// ==================================================

void handleLine(char *line, unsigned long now)
{

    JsonDocument doc;

    if (deserializeJson(doc, line))
    {
        logLine("bad line");
        return;
    }

    if (doc["cmd"].is<const char *>())
    {
        handleCommand(doc, now);
        return;
    }

    if (!doc["hb"].is<long>())
    {
        logLine("unknown line");
        return;
    }

    lastPiHb = now;

    if (!piAlive)
    {
        piAlive = true;
        logLine("pi back");
        resendState();
    }

    // A heartbeat without st only keeps the link alive.
    // Never treat a missing st as "normal" (that would release es).
    if (!doc["st"].is<const char *>())
        return;

    const char *st = doc["st"];

    if (!strcmp(st, "normal"))
    {
        piState = PiState::NORMAL;
    }
    else if (!strcmp(st, "warning"))
    {
        piState = PiState::WARNING;
    }
    else if (!strcmp(st, "danger"))
    {
        piState = PiState::DANGER;
    }
    else
    {
        logLine("bad st");
        return;
    }

    // React in the same loop pass (PROTOCOL 4: danger -> motor 0 <= 20 ms).
    updateSafety(now);
}

void serviceSerial()
{

    int budget = 256;

    while (Serial.available() && budget-- > 0)
    {

        char c = Serial.read();

        if (c == '\n' || c == '\r')
        {

            if (!discardLine && rxLen > 0)
            {
                rxBuf[rxLen] = '\0';
                handleLine(rxBuf, millis());
            }

            rxLen = 0;
            discardLine = false;
        }
        else if (!discardLine)
        {

            if (rxLen < sizeof(rxBuf) - 1)
            {
                rxBuf[rxLen++] = c;
            }
            else
            {
                rxLen = 0;
                discardLine = true;
                logLine("line too long");
            }
        }
    }
}

// ==================================================
// 25. Setup
// ==================================================

void setup()
{

    Serial.begin(115200);

    pinMode(PIN_SELECT, INPUT);
    pinMode(PIN_EXECUTE, INPUT);

    bool pwmOK = true;

    pwmOK &= ledcAttach(MOTOR1_POS, MOTOR_FREQ, BITS);
    pwmOK &= ledcAttach(MOTOR1_NEG, MOTOR_FREQ, BITS);
    pwmOK &= ledcAttach(MOTOR2_POS, MOTOR_FREQ, BITS);
    pwmOK &= ledcAttach(MOTOR2_NEG, MOTOR_FREQ, BITS);
    pwmOK &= ledcAttach(PIN_SERVO, SERVO_FREQ, BITS);

    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    control_motor(MOTOR2_POS, MOTOR2_NEG, 0);

    analogReadResolution(12);
    analogSetPinAttenuation(PIN_ADC, ADC_11db);

    prefsReady = prefs.begin("elevator", false);

    if (prefsReady)
    {
        currentFloor = prefs.getInt("floor", MIN_FLOOR);
    }

    currentFloor = constrain(currentFloor, MIN_FLOOR, MAX_FLOOR);
    targetFloor = currentFloor;
    startFloor = currentFloor;

    atFloor = markerNow();

    // The stored floor is trusted only if the car sits on a floor marker.
    positionValid = prefsReady && atFloor;

    hardwareReady = pwmOK && prefsReady;

    if (hardwareReady)
        servo_write_deg(CLOSE_ANGLE);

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

    if (!hardwareReady)
    {
        enterFault("hardware_init");
    }
    else if (!positionValid)
    {
        enterFault("position_unknown");
    }

    sendHeartbeat();
    lastHbTx = millis();
}

// ==================================================
// 26. Main Loop
// ==================================================

void loop()
{

    serviceSerial(); // st handled immediately inside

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
