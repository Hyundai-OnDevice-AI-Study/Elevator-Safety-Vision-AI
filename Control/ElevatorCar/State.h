#pragma once
#include <Preferences.h>
extern Preferences prefs;
extern int currentFloor;
extern int targetFloor;
extern int moveFloor;
extern int departureFloor;
extern bool departureValid;
extern bool rescueActive;
extern bool fault;
extern bool es;
extern bool blk;
extern bool piAlive;
extern bool doorReopen;
extern bool rescueRequested;
extern bool rescueAbort;
extern bool rescueDoorHold;
extern int lastDir;
extern bool betweenFloors;
extern const char *doorState;
extern const char *carState;
extern unsigned long lastPiHb;
extern unsigned long lastHbTx;
extern unsigned int hbCount;
extern long lastSeq;
extern char rxBuf[160];
extern int rxLen;
