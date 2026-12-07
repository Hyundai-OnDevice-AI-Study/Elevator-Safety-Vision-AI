// 호스트(PC/Pi)에서 ESP32 펌웨어(.ino)를 그대로 돌리기 위한 최소 Arduino API 흉내. e2e 시험용.
#pragma once
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define ADC_11db 3

struct SimSerial {
    void begin(long) {}
    int available();
    int read();
    size_t write(uint8_t c);
    size_t write(const uint8_t *b, size_t n);
    void print(const char *s);
    void print(int v);
    void print(long v);
    void print(unsigned long v);
    void println(const char *s);
    void println(int v);
    void println(long v);
    void println(unsigned long v);
    void println();
};
extern SimSerial Serial;

unsigned long millis();
void delay(unsigned long ms);
int analogRead(int pin);
int digitalRead(int pin);
void pinMode(int, int);
bool ledcAttach(int pin, int freq, int bits);
void ledcWrite(int pin, int duty);
void analogReadResolution(int);
void analogSetPinAttenuation(int, int);

template <class T, class L, class H> T constrain(T x, L lo, H hi) { return x < lo ? lo : (x > hi ? hi : x); }
