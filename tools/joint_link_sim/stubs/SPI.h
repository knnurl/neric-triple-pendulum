/* Host stand-in for the Arduino SPI class. transfer16() goes to the
 * simulated AS5047Ps in sim_platform.cpp, routed by which chip select is low. */
#pragma once
#include "Arduino.h"

#define SPI_MODE1 1

class SPISettings {
public:
    SPISettings() {}
    SPISettings(uint32_t, uint8_t, uint8_t) {}
};

class SPIClass {
public:
    void     begin(int8_t sck, int8_t miso, int8_t mosi, int8_t ss);
    void     beginTransaction(SPISettings) {}
    void     endTransaction() {}
    uint16_t transfer16(uint16_t data);
};
extern SPIClass SPI;
