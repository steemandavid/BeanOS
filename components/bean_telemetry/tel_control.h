#pragma once
// tel_control.h — the craft side of the control over the radio (tel_link.h). Only for bean_telemetry.c
#include "esp_err.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Starts the task. Only with a telemetry.key: without it nobody can prove who asks
esp_err_t tel_control_start(const char *telemetry_key);

// From the ESP-NOW receive callback: a frame of the dongle. Never waits
void tel_control_received(const uint8_t *data, size_t len);

// bean_telemetry.c: sends one frame to the dongle and waits until it was confirmed. false: not confirmed
bool tel_send_confirmed(const uint8_t *data, size_t len);
