/**
 * as5047p.cpp: see as5047p.h. Register map and frame format from the
 * AS5047P datasheet: command = PARC | R/W | ADDR[13:0], reply =
 * PARD | EF | DATA[13:0], both with even parity over all 16 bits.
 */
#include "as5047p.h"
#include "joint_radio_proto.h"

namespace {

constexpr uint16_t kRegErrfl    = 0x0001;
constexpr uint16_t kRegDiaagc   = 0x3FFC;
constexpr uint16_t kRegAnglecom = 0x3FFF;

constexpr uint16_t kEf = 0x4000;   /* reply: error flag */

constexpr uint16_t read_cmd(uint16_t addr)
{
    uint16_t c = (uint16_t)(0x4000u | (addr & 0x3FFFu));
    return (__builtin_popcount(c) & 1) ? (uint16_t)(c | 0x8000u) : c;
}

constexpr uint16_t kCmdErrfl = read_cmd(kRegErrfl);      /* 0x4001 */
constexpr uint16_t kCmdDiag  = read_cmd(kRegDiaagc);     /* 0xFFFC */
constexpr uint16_t kCmdAngle = read_cmd(kRegAnglecom);   /* 0xFFFF */

static_assert(kCmdErrfl == 0x4001 && kCmdDiag == 0xFFFC && kCmdAngle == 0xFFFF,
              "AS5047P command parity");

inline bool parity_ok(uint16_t w) { return (__builtin_popcount(w) & 1) == 0; }

}  // namespace

void As5047p::begin(SPIClass *spi, int cs_pin, uint32_t clock_hz)
{
    spi_ = spi;
    cs_ = cs_pin;
    settings_ = SPISettings(clock_hz, MSBFIRST, SPI_MODE1);
    pinMode(cs_, OUTPUT);
    digitalWrite(cs_, HIGH);
    prev_cmd_ = 0;
    err_pending_ = false;
    state_ = 0;
    agc_ = 0;
}

uint16_t As5047p::xfer(uint16_t cmd)
{
    digitalWrite(cs_, LOW);
    delayMicroseconds(1);                 /* tL >= 350 ns */
    uint16_t r = spi_->transfer16(cmd);
    digitalWrite(cs_, HIGH);
    delayMicroseconds(1);                 /* tCSn >= 350 ns before the next frame */
    return r;
}

void As5047p::read(uint16_t *raw, uint8_t *diag, uint8_t *agc)
{
    uint8_t events = 0;

    spi_->beginTransaction(settings_);

    /* Frame 1: ask for the angle. The reply answers last call's frame 2. */
    uint16_t r1 = xfer(kCmdAngle);
    if (!parity_ok(r1)) {
        events |= JR_DIAG_RXPAR;
    } else if (prev_cmd_ == kCmdDiag) {
        agc_ = (uint8_t)(r1 & 0xFFu);
        state_ = (uint8_t)((r1 >> 8) & 0x0Fu);          /* LF, COF, MAGH, MAGL */
        if (r1 & kEf) err_pending_ = true;
    } else if (prev_cmd_ == kCmdErrfl) {
        events |= (uint8_t)((r1 & 0x07u) << 4);         /* FRERR, INVCOMM, PARERR */
        err_pending_ = false;                           /* reading ERRFL clears it */
    }

    /* Frame 2: ask for diagnostics. The reply is the angle frame 1 latched. */
    uint16_t next = err_pending_ ? kCmdErrfl : kCmdDiag;
    uint16_t r2 = xfer(next);
    prev_cmd_ = next;

    spi_->endTransaction();

    bool ok = true;
    if (!parity_ok(r2)) {
        events |= JR_DIAG_RXPAR;
        ok = false;
    } else if (r2 & kEf) {
        err_pending_ = true;
        ok = false;
    }
    if (!(state_ & JR_DIAG_LF) || (state_ & JR_DIAG_COF)) ok = false;

    uint16_t w = (uint16_t)(r2 & JR_RAW_MASK);
    if (state_ & (JR_DIAG_MAGH | JR_DIAG_MAGL)) w |= JR_RAW_WEAK;
    if (!ok) w |= JR_RAW_BAD;

    *raw = w;
    *diag = (uint8_t)(state_ | events);
    *agc = agc_;
}
