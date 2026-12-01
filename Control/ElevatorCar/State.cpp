#include "State.h"
Preferences prefs;
int currentFloor = 1;
int targetFloor = 1;
int moveFloor = 0;
int departureFloor = 0;
bool departureValid = false;
bool rescueActive = false;

bool fault = false;

// 프로토콜 상태
bool es = false;            // 비상정지 래치 (emergency_reset 으로만 해제)
bool blk = false;           // 출발 보류 (block_start / block_end)
bool piAlive = true;        // Pi 하트비트가 오는 중인지
bool doorReopen = false;    // Pi 가 문 열기를 요청함

// 구조 동작 상태
bool rescueRequested = false;   // Pi 가 rescue 를 보냄 (loop 에서 실행)
bool rescueAbort = false;       // 구조 이동 중 다시 비상정지가 옴
bool rescueDoorHold = false;    // 구조로 연 문을 비상정지 해제 전까지 열어 둠
int lastDir = 0;                // 마지막 이동 방향 (+1 상승, -1 하강)
bool betweenFloors = false;     // 비상정지로 층 사이에 멈춤

const char *doorState = "closed";   // open / closing / closed
const char *carState = "stopped";   // moving / stopped

unsigned long lastPiHb = 0;
unsigned long lastHbTx = 0;
unsigned int hbCount = 0;
long lastSeq = -1;

char rxBuf[160];
int rxLen = 0;

