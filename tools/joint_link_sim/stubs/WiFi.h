/* Host stand-in for the Arduino WiFi object (mode, sleep, MAC only). */
#pragma once
#include "Arduino.h"

#define WIFI_STA 1

typedef enum { WIFI_POWER_8_5dBm = 34 } wifi_power_t;   /* the node caps TX power on the Super Minis */

class WiFiClass {
public:
    void   mode(int) {}
    void   disconnect() {}
    void   setSleep(bool) {}
    bool   setTxPower(wifi_power_t) { return true; }
    String macAddress();
};
extern WiFiClass WiFi;
