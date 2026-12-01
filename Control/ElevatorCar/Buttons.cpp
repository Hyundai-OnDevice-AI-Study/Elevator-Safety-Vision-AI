#include "Config.h"
#include "State.h"
#include "Hardware.h"
#include "Protocol.h"
#include "Door.h"
#include "Motion.h"
#include "Rescue.h"
#include "Buttons.h"

void wait_release(int pin) {
    while (digitalRead(pin) == HIGH) {
        service();
        delay(10);
    }
}

void process_buttons() {
    // GPIO 35: 목표층 선택
    if (digitalRead(PIN_SELECT) == HIGH) {
        targetFloor++;
        if (targetFloor > MAX_FLOOR) targetFloor = MIN_FLOOR;
        Serial.print("# Target Floor: ");
        Serial.println(targetFloor);
        wait_ms(300);
        wait_release(PIN_SELECT);
    }

    // GPIO 34: 이동 실행
    else if (digitalRead(PIN_EXECUTE) == HIGH) {
        moveFloor = targetFloor - currentFloor;

        if (es || blk || !piAlive) {
            log_line(es ? "start ignored (es)" : blk ? "start ignored (blk)" : "start ignored (no_pi)");
            moveFloor = 0;
        } else {
            bool success = true;
            if (moveFloor > 0) {
                success = move_car(+1);
            } else if (moveFloor < 0) {
                success = move_car(-1);
            } else {
                log_line("Already at Target Floor");
            }
            if (success) {
                door_control();
            }
        }
        wait_ms(300);
        wait_release(PIN_EXECUTE);
    }

    else {
        control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
    }

}
