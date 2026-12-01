#pragma once
#include <Arduino.h>
#include <ArduinoJson.h>
void send_json(JsonDocument &doc);
void log_line(const char *msg);
void send_kind(const char *kind, const char *value);
void send_ack(long seq);
void send_nack(long seq, const char *err);
void set_door(const char *v);
void set_car(const char *v);
void send_heartbeat();
void handle_line(char *line);
void service();
void wait_ms(unsigned long ms);
void init_protocol();
