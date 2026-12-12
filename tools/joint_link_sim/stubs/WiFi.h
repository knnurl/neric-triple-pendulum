/* Host stand-in for the Arduino WiFi object (mode, sleep, MAC only). */
#pragma once
#include "Arduino.h"

#define WIFI_STA 1

class WiFiClass {
public:
    void   mode(int) {}
    void   disconnect() {}
    void   setSleep(bool) {}
    String macAddress();
};
extern WiFiClass WiFi;
