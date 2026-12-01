#include "Config.h"
#include "State.h"
#include "Hardware.h"
#include "Protocol.h"
#include "Door.h"
#include "Motion.h"
#include "Rescue.h"
#include "Buttons.h"

bool stop_with_error() {
    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    fault = true;
    set_car("stopped");
    send_kind("fault", "motor_timeout");
    log_line("ERROR: Motor Timeout. Check position before restarting.");
    return false;
}

bool move_car(int dir) {
    if (analogRead(PIN_ADC) >= FLOOR_THRESHOLD || currentFloor < MIN_FLOOR || currentFloor > MAX_FLOOR) {
        fault = true;
        send_kind("fault", "departure_unverified");
        return false;
    }
    departureFloor = currentFloor;
    departureValid = true;
    log_line(dir > 0 ? "Moving Up" : "Moving Down");

    unsigned long startTime = millis();
    unsigned long lastPrint = 0;
    bool detected = analogRead(PIN_ADC) < FLOOR_RELEASE;   // 출발층 중복 감지 방지

    control_motor(MOTOR1_POS, MOTOR1_NEG, dir > 0 ? UP_SPEED : DOWN_SPEED);
    set_car("moving");
    lastDir = dir;
    betweenFloors = false;

    while (dir > 0 ? moveFloor > 0 : moveFloor < 0) {
        service();
        if (es) {                                          // 비상정지가 들어옴
            control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
            set_car("stopped");
            betweenFloors = analogRead(PIN_ADC) >= FLOOR_THRESHOLD;
            return false;                                  // 문은 열지 않는다 (구조는 Pi 명령으로)
        }

        if (millis() - startTime >= TIMEOUT_MS) {
            return stop_with_error();
        }

        int adcValue = analogRead(PIN_ADC);
        if (adcValue < FLOOR_THRESHOLD && !detected) {     // 새로운 층 감지
            detected = true;
            moveFloor -= dir;
            currentFloor += dir;
            SaveFloor(currentFloor);
                    log_line("Floor Detected");
        } else if (adcValue >= FLOOR_RELEASE) {            // 기존 층에서 벗어남
            detected = false;
        }

        if (millis() - lastPrint >= 500) {                 // 디버그 출력 (원래 100ms, 줄 수를 줄임)
            lastPrint = millis();
            Serial.print("# ADC: ");
            Serial.print(adcValue);
            Serial.print(" | Floor: ");
            Serial.print(currentFloor);
            Serial.print(" | Remaining: ");
            Serial.println(moveFloor);
        }
        delay(10);
    }

    control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    set_car("stopped");
    departureValid = false;
    log_line(dir > 0 ? "Up Complete" : "Down Complete");
    return true;
}
