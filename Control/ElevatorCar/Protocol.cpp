#include "Config.h"
#include "State.h"
#include "Hardware.h"
#include "Protocol.h"
#include "Door.h"
#include "Motion.h"
#include "Rescue.h"
#include "Buttons.h"

void send_json(JsonDocument &doc) {
    serializeJson(doc, Serial);
    Serial.println();
}

void log_line(const char *msg) {          // 디버그 줄: 반드시 "# " 로 시작
    Serial.print("# ");
    Serial.println(msg);
}

void send_kind(const char *kind, const char *value) {
    JsonDocument d;
    d["kind"] = kind;
    d["value"] = value;
    send_json(d);
}

void send_ack(long seq) {
    JsonDocument d;
    d["ack"] = seq;
    send_json(d);
}

void send_nack(long seq, const char *err) {
    JsonDocument d;
    d["ack"] = seq;
    d["ok"] = 0;
    d["err"] = err;
    send_json(d);
}

void set_door(const char *v) {
    if (strcmp(doorState, v) != 0) {
        doorState = v;
        send_kind("door", v);
    }
}

void set_car(const char *v) {
    if (strcmp(carState, v) != 0) {
        carState = v;
        send_kind("car", v);
    }
}

void send_heartbeat() {
    JsonDocument d;
    hbCount = hbCount % 65535 + 1;
    d["hb"] = hbCount;
    d["door"] = doorState;
    d["car"] = carState;
    d["blk"] = blk ? 1 : 0;
    d["es"] = es ? 1 : 0;
    d["fl"] = currentFloor;
    send_json(d);
}

void handle_line(char *line) {
    // 예전 방식 긴급정지 명령 "STOP" 도 그대로 받는다 (2026-11-26 버전과 호환)
    if (strcmp(line, "STOP") == 0) {
        control_motor(MOTOR1_POS, MOTOR1_NEG, 0);
        control_motor(MOTOR2_POS, MOTOR2_NEG, 0);
        es = true;
        doorReopen = false;
        rescueAbort = true;
        rescueRequested = false;
        moveFloor = 0;
        set_car("stopped");
        log_line("EMERGENCY STOP (STOP)");
        return;
    }

    JsonDocument d;
    if (deserializeJson(d, line)) {
        log_line("bad line");
        return;
    }

    // Pi 하트비트 {"hb":n}
    if (d["hb"].is<long>()) {
        lastPiHb = millis();
        if (!piAlive) {
            piAlive = true;
            log_line("pi back");
        }
        return;
    }

    if (!d["seq"].is<long>()) {
        log_line("no seq");
        return;
    }
    long seq = d["seq"];

    // 같은 seq 재전송: 다시 실행하지 않고 ack 만
    if (seq == lastSeq) {
        send_ack(seq);
        return;
    }
    lastSeq = seq;

    const char *target = d["target"] | "";
    const char *action = d["action"] | "";

    if (!strcmp(target, "car") && !strcmp(action, "emergency_stop")) {
        control_motor(MOTOR1_POS, MOTOR1_NEG, 0);          // 받은 즉시 모터 0
        control_motor(MOTOR2_POS, MOTOR2_NEG, 0);
        es = true;
        doorReopen = false;
        moveFloor = 0;                                     // 이동 루프를 빠져나가게
        rescueRequested = false;
        rescueAbort = true;                                // 구조 이동 중이었다면 그것도 멈춤
        send_ack(seq);
        set_car("stopped");
        log_line("EMERGENCY STOP");
    } else if (!strcmp(target, "car") && !strcmp(action, "emergency_reset")) {
        if (rescueActive || rescueRequested || departureValid || betweenFloors || fault) {
            send_nack(seq, "recovery_required");
        } else {
            es = false;
            send_ack(seq);
        }
    } else if (!strcmp(target, "car") && !strcmp(action, "rescue")) {
        if (!es) {
            send_nack(seq, "no_estop");                    // 비상정지 뒤에만 허용
        } else if (!strcmp(carState, "moving")) {
            send_nack(seq, "car_moving");
        } else if (fault) {
            send_nack(seq, "fault");
        } else if (!departureValid || rescueActive || !piAlive || strcmp(doorState, "closed") != 0) {
            send_nack(seq, "rescue_not_ready");
        } else {
            rescueRequested = true;                        // 실제 이동은 loop() 에서
            rescueAbort = false;
            send_ack(seq);
        }
    } else if (!strcmp(target, "car") && !strcmp(action, "block_start")) {
        blk = true;
        send_ack(seq);
    } else if (!strcmp(target, "car") && !strcmp(action, "block_end")) {
        blk = false;
        send_ack(seq);
    } else if (!strcmp(target, "door") && !strcmp(action, "open")) {
        if (!strcmp(carState, "moving")) {
            send_nack(seq, "car_moving");
        } else if (es || fault || betweenFloors) {
            send_nack(seq, "door_blocked");
        } else {
            doorReopen = true;
            send_ack(seq);
        }
    } else if (!strcmp(target, "esp32") && !strcmp(action, "report")) {
        send_ack(seq);
        send_kind("door", doorState);
        send_kind("car", carState);
    } else {
        send_nack(seq, "unknown");
    }
}

void service() {
    while (Serial.available()) {
        char c = Serial.read();
        if (c == '\n' || c == '\r') {
            if (rxLen > 0) {
                rxBuf[rxLen] = '\0';
                handle_line(rxBuf);
                rxLen = 0;
            }
        } else if (rxLen < (int)sizeof(rxBuf) - 1) {
            rxBuf[rxLen++] = c;
        } else {
            rxLen = 0;                                     // 너무 긴 줄은 버림
            log_line("line too long");
        }
    }

    unsigned long now = millis();
    if (now - lastHbTx >= HB_PERIOD_MS) {
        lastHbTx = now;
        send_heartbeat();
    }
    if (piAlive && now - lastPiHb > PI_TIMEOUT_MS) {
        piAlive = false;
        log_line("pi lost: departures blocked");
    }
}

void wait_ms(unsigned long ms) {
    unsigned long start = millis();
    while (millis() - start < ms) {
        service();
        delay(5);
    }
}

void init_protocol() {
    // 부팅 알림과 현재 상태
    JsonDocument h;
    h["hello"] = 1;
    h["fw"] = FW_VERSION;
    h["proto"] = PROTO_VERSION;
    send_json(h);
    send_kind("door", doorState);
    send_kind("car", carState);

    lastPiHb = millis();
}
