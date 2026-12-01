#pragma once
#include <Arduino.h>
const int MOTOR1_POS = 13;
const int MOTOR1_NEG = 16;

const int MOTOR2_POS = 14;
const int MOTOR2_NEG = 17;

const int PIN_SERVO = 18;

const int PIN_SELECT = 35;
const int PIN_EXECUTE = 34;

const int PIN_ADC = 32;

// ========================================
// PWM 설정
// ========================================
const int MOTOR_FREQ = 500;
const int SERVO_FREQ = 50;

const int BITS = 10;
const int MAX_DUTY = (1 << BITS) - 1;

// ========================================
// 엘리베이터 설정
// ========================================
const int MIN_FLOOR = 1;
const int MAX_FLOOR = 5;

const int OPEN_ANGLE = 178;
const int CLOSE_ANGLE = 2;

const int UP_SPEED = 1000;
const int DOWN_SPEED = -1000;

// 층 감지 기준 (팀 main 브랜치 2026-11-26 버전 값. 원래 키트 코드는 500 / 600)
const int FLOOR_THRESHOLD = 100;
const int FLOOR_RELEASE = 180;

const unsigned long TIMEOUT_MS = 15000;

const unsigned long DOOR_OPEN_HOLD_MS = 2000;   // 문 열림 유지 (원래 delay(2000))
const unsigned long DOOR_CLOSE_MS = 500;        // 서보가 닫히는 시간 (원래 delay(500))

// ========================================
// 구조 동작 설정
// ========================================
const int RESCUE_SPEED = 700;                   // 구조 이동 속도 (평소 1000). 모터가 안 돌면 올린다
const unsigned long RESCUE_TIMEOUT_MS = 8000; // 층 감지 사이 최대 시간 (실측 필요)
const unsigned long RESCUE_TOTAL_TIMEOUT_MS = 32000; // 최대 4구간, 실측 필요

// ========================================
// 프로토콜 설정
// ========================================
const char * const FW_VERSION = "car-0.4";
const int PROTO_VERSION = 1;
const unsigned long HB_PERIOD_MS = 200;         // ESP32 → Pi 하트비트
const unsigned long PI_TIMEOUT_MS = 600;        // Pi 하트비트가 이만큼 없으면 "Pi 없음"

