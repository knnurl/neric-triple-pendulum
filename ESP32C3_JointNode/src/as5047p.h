/**
 * as5047p.h: one AS5047P on a shared SPI bus, with its own chip select.
 *
 *  SPI mode 1, 16-bit frames, MSB first. Chip select is driven by hand with
 *  1 us guards, so tL and tCSn (both >= 350 ns) hold at any clock.
 *
 *  Each read() is two frames:
 *    frame 1 sends READ ANGLECOM. Its reply answers the previous read()'s
 *            frame 2 (DIAAGC, or ERRFL after an error flag).
 *    frame 2 sends READ DIAAGC (or ERRFL). Its reply is the angle latched at
 *            the end of frame 1, so the angle is fresh, not one call old.
 *  The diagnostics therefore lag the angle by one call (1 ms at 1 kHz).
 *
 *  An absent sensor reads as all ones (MISO pulled up: error flag set) or
 *  all zeros (LF = 0), and both come out as JR_RAW_BAD.
 */
#pragma once

#include <Arduino.h>
#include <SPI.h>

class As5047p {
public:
    void begin(SPIClass *spi, int cs_pin, uint32_t clock_hz);

    /* raw: angle counts plus JR_RAW_WEAK / JR_RAW_BAD.
     * diag: JR_DIAG_* (DIAAGC state plus this call's events).
     * agc: AGC value from the latest DIAAGC. */
    void read(uint16_t *raw, uint8_t *diag, uint8_t *agc);

private:
    uint16_t xfer(uint16_t cmd);

    SPIClass   *spi_ = nullptr;
    SPISettings settings_;
    int         cs_ = -1;
    uint16_t    prev_cmd_ = 0;      /* command answered by the next frame 1 */
    bool        err_pending_ = false;
    uint8_t     state_ = 0;         /* JR_DIAG_LF..JR_DIAG_MAGL */
    uint8_t     agc_ = 0;
};
