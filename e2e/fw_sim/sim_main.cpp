// ESP32 펌웨어(new_elev .ino)를 호스트에서 돌리는 시뮬레이터 (e2e 시험용).
//   시리얼    : stdin/stdout (run_e2e 가 가상 시리얼 포트(pty)에 연결)
//   버튼      : SIM_BUTTONS 파이프에서 "35"(select) / "34"(execute) 한 줄 = 120 ms 누름
//   층 센서   : 모터 PWM 으로 카 위치를 적분, 층 마커 근처면 ADC 100, 아니면 1000
//   이동 속도 : PWM 600 일 때 한 층 SIM_FLOOR_S 초 (기본 2.0)
#include "Arduino.h"
#include <chrono>
#include <cmath>
#include <fcntl.h>
#include <thread>
#include <unistd.h>

SimSerial Serial;

static auto T0 = std::chrono::steady_clock::now();
static int duty[64];
static double pos = 0.0;              // 층 단위 위치 (1층 = 0)
static double floorS = 2.0;
static unsigned long pressUntil[64];
static int btnFd = -1;
static char btnBuf[64];
static int btnLen = 0;
static char rx[512];
static int rxHead = 0, rxTail = 0;

unsigned long millis() {
    return (unsigned long)std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - T0).count();
}
void delay(unsigned long ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
void pinMode(int, int) {}
bool ledcAttach(int, int, int) { return true; }
void ledcWrite(int pin, int d) { if (pin >= 0 && pin < 64) duty[pin] = d; }
void analogReadResolution(int) {}
void analogSetPinAttenuation(int, int) {}

int analogRead(int) {
    double frac = fabs(pos - std::round(pos));
    return frac < 0.04 ? 100 : 1000;
}

int digitalRead(int pin) { return (pin >= 0 && pin < 64 && millis() < pressUntil[pin]) ? HIGH : LOW; }

static void pumpSerial() {
    char b[256];
    ssize_t n = ::read(0, b, sizeof(b));
    for (ssize_t i = 0; i < n; i++) {
        int next = (rxHead + 1) % (int)sizeof(rx);
        if (next != rxTail) { rx[rxHead] = b[i]; rxHead = next; }
    }
}
int SimSerial::available() { pumpSerial(); return (rxHead - rxTail + (int)sizeof(rx)) % (int)sizeof(rx); }
int SimSerial::read() {
    if (rxHead == rxTail) return -1;
    int c = (unsigned char)rx[rxTail];
    rxTail = (rxTail + 1) % (int)sizeof(rx);
    return c;
}
size_t SimSerial::write(uint8_t c) { return ::write(1, &c, 1); }
size_t SimSerial::write(const uint8_t *b, size_t n) { return ::write(1, b, n); }
void SimSerial::print(const char *s) { ::write(1, s, strlen(s)); }
void SimSerial::print(int v) { char b[24]; snprintf(b, sizeof(b), "%d", v); print(b); }
void SimSerial::print(long v) { char b[24]; snprintf(b, sizeof(b), "%ld", v); print(b); }
void SimSerial::print(unsigned long v) { char b[24]; snprintf(b, sizeof(b), "%lu", v); print(b); }
void SimSerial::println(const char *s) { print(s); print("\r\n"); }
void SimSerial::println(int v) { print(v); print("\r\n"); }
void SimSerial::println(long v) { print(v); print("\r\n"); }
void SimSerial::println(unsigned long v) { print(v); print("\r\n"); }
void SimSerial::println() { print("\r\n"); }

static void pumpButtons() {
    if (btnFd < 0) return;
    char b[32];
    ssize_t n = ::read(btnFd, b, sizeof(b));
    for (ssize_t i = 0; i < n; i++) {
        if (b[i] == '\n') {
            btnBuf[btnLen] = 0;
            int pin = atoi(btnBuf);
            if (pin > 0 && pin < 64) pressUntil[pin] = millis() + 120;
            btnLen = 0;
        } else if (btnLen < (int)sizeof(btnBuf) - 1) {
            btnBuf[btnLen++] = b[i];
        }
    }
}

// .ino 를 그대로 포함한다 (setup / loop)
#include FIRMWARE

int main() {
    fcntl(0, F_SETFL, fcntl(0, F_GETFL) | O_NONBLOCK);
    fcntl(1, F_SETFL, fcntl(1, F_GETFL) | O_NONBLOCK);   // 아무도 안 읽으면 버림 (실제 UART 처럼)
    if (const char *f = getenv("SIM_FLOOR_S")) floorS = atof(f);
    if (const char *f = getenv("SIM_FLOOR")) pos = atoi(f) - 1;
    if (const char *p = getenv("SIM_BUTTONS")) btnFd = open(p, O_RDONLY | O_NONBLOCK);
    setup();
    unsigned long last = millis();
    while (true) {
        pumpButtons();
        loop();
        unsigned long t = millis();
        double dt = (t - last) / 1000.0;
        last = t;
        int speed = duty[13] - duty[16];                 // MOTOR1_POS - MOTOR1_NEG
        pos += speed / 600.0 / floorS * dt;
        std::this_thread::sleep_for(std::chrono::microseconds(500));
    }
}
