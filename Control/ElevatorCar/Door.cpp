#include "Config.h"
#include "State.h"
#include "Hardware.h"
#include "Protocol.h"
#include "Door.h"
#include "Motion.h"
#include "Rescue.h"
#include "Buttons.h"

void door_control() {
    doorReopen = false;

    while (true) {
        log_line("Door Open");
        servo_write_deg(OPEN_ANGLE);
        set_door("open");

        // 열림 유지. 이 동안 Pi 가 문 열기를 보내면 유지 시간을 처음부터 다시 센다
        unsigned long start = millis();
        while (millis() - start < DOOR_OPEN_HOLD_MS) {
            service();
            if (doorReopen) {
                doorReopen = false;
                start = millis();
            }
            delay(5);
        }

        log_line("Door Close");
        servo_write_deg(CLOSE_ANGLE);
        set_door("closing");

        // 닫히는 중. Pi 가 문 열기를 보내면 다시 연다
        bool reopened = false;
        start = millis();
        while (millis() - start < DOOR_CLOSE_MS) {
            service();
            if (doorReopen) {
                doorReopen = false;
                reopened = true;
                break;
            }
            delay(5);
        }
        if (!reopened) {
            set_door("closed");
            return;
        }
    }
}
