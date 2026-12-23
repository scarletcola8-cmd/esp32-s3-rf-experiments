#pragma once
#include <stdbool.h>

#ifndef OTA_BUILD_TAG
#define OTA_BUILD_TAG "headless-vlbi4"
#endif

/* Try to start Wi-Fi STA + LAN OTA HTTP server (port 3232) from NVS "lan_ota" profile.
 * Returns true if profile was found and Wi-Fi/OTA started. */
bool vlbi_ota_start(void);

/* Stop OTA HTTP server and deinit Wi-Fi so esp_sdr can take over the radio cleanly. */
void vlbi_ota_stop(void);

bool vlbi_ota_is_running(void);
