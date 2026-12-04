#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>

void sendJSON(JsonDocument &doc);
void sendKind(const char *kind, const char *value);
void logLine(const char *fmt, ...);
void sendHeartbeat();
void updateHeartbeat(unsigned long now);
const char *doorValue();
const char *carValue();
void reportDoor();
void reportCar();
void resendState();
void handleCommand(JsonDocument &doc, unsigned long now);
void handleLine(char *line, unsigned long now);
void serviceSerial();
