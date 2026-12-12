/* Host stand-in for HardwareSerial: the display's UART to the STM32 becomes a
 * TCP connection to tools/esp_link_sim.py (the simulated STM32). write() is
 * atomic per call, like the core's UART mutex. */
#pragma once
#include "Arduino.h"

#define SERIAL_8N1 0x800001c

class HardwareSerial {
public:
    explicit HardwareSerial(int) {}
    void   setRxBufferSize(size_t) {}
    void   begin(unsigned long baud, uint32_t config, int8_t rx_pin, int8_t tx_pin);
    size_t write(const uint8_t *buf, size_t n);
    int    available();
    int    read();
};
