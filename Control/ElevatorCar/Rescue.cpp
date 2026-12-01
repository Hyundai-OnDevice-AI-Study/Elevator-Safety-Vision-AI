#include "Config.h"
#include "State.h"
#include "Hardware.h"
#include "Protocol.h"
#include "Door.h"
#include "Motion.h"
#include "Rescue.h"
#include "Buttons.h"

void rescue_fail(const char *reason) {
    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    control_motor(MOTOR2_POS, MOTOR2_NEG, 0);
    set_car("stopped");
    rescueActive = false;
    rescueRequested = false;
    fault = true; // 위치 재검증 없이 재시도하지 않음
    send_kind("rescue", "failed");
    send_kind("fault", reason);
}

void do_rescue() {
    rescueRequested = false;
    if (!es || fault || !departureValid || rescueAbort || !piAlive ||
        strcmp(doorState, "closed") != 0 ||
        (lastDir != 1 && lastDir != -1)) {
        send_kind("rescue", "failed");
        return;
    }
    int dir = -lastDir;
    if (departureFloor < MIN_FLOOR || departureFloor > MAX_FLOOR ||
        (departureFloor - currentFloor) * dir < 0) {
        rescue_fail("rescue_position_invalid");
        return;
    }
    rescueActive = true;
    send_kind("rescue", "start");
    int adc = analogRead(PIN_ADC);
    // 정지 후 센서 상태가 바뀌면 위치를 추정하지 않고 중단
    if (betweenFloors != (adc >= FLOOR_THRESHOLD)) {
        rescue_fail("rescue_position_uncertain");
        return;
    }
    bool firstReturn = betweenFloors;
    bool detected = !betweenFloors;
    unsigned long start = millis();
    unsigned long lastDetection = start;
    if (currentFloor != departureFloor || firstReturn) {
        control_motor(MOTOR1_POS, MOTOR1_NEG, dir * RESCUE_SPEED);
        set_car("moving");
        while (true) {
            service();
            if (rescueAbort || !piAlive || !es) {
                rescue_fail("rescue_aborted");
                return;
            }
            if (millis() - start >= RESCUE_TOTAL_TIMEOUT_MS ||
                millis() - lastDetection >= RESCUE_TIMEOUT_MS) {
                rescue_fail("rescue_timeout");
                return;
            }
            adc = analogRead(PIN_ADC);
            if (adc < FLOOR_THRESHOLD && !detected) {
                detected = true;
                if (firstReturn) {
                    firstReturn = false; // 마지막 감지층 재진입: 층수 유지
                } else {
                    currentFloor += dir;
                }
                if (currentFloor < MIN_FLOOR || currentFloor > MAX_FLOOR) {
                    rescue_fail("rescue_floor_range");
                    return;
                }
                SaveFloor(currentFloor);
                lastDetection = millis();
                Serial.print("# Rescue Floor: ");
                Serial.println(currentFloor);
                if (currentFloor == departureFloor) break;
            } else if (adc >= FLOOR_RELEASE) {
                detected = false;
            }
            delay(10);
        }
    }
    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    set_car("stopped");
    service();
    if (rescueAbort || !piAlive || !es || currentFloor != departureFloor ||
        analogRead(PIN_ADC) >= FLOOR_THRESHOLD) {
        rescue_fail("rescue_arrival_unverified");
        return;
    }
    betweenFloors = false;
    targetFloor = currentFloor;
    moveFloor = 0;
    SaveFloor(currentFloor);
    departureValid = false;
    rescueActive = false;
    servo_write_deg(OPEN_ANGLE);
    set_door("open");
    rescueDoorHold = true;
    send_kind("rescue", "done");
    log_line("Rescue done: returned to departure floor");
}

bool handle_rescue_hold() {
    if (rescueDoorHold) {
        doorReopen = false;
        if (!es) {
            rescueDoorHold = false;
            door_control();
        }
        delay(10);
        return true;
    }

    return false;
}
