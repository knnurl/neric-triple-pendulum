/**
 * joint_radio_proto.h: joints 2 and 3 over the radio.
 *
 *  Link 2 carries a XIAO ESP32C3 that reads the joint 2 and joint 3 AS5047Ps
 *  at 1 kHz and broadcasts one ESP-NOW packet per sample. A second XIAO on
 *  the cart (ESP32C3_CartReceiver) forwards each packet to the STM32 as
 *  esp_link frame ESPLINK_TYPE_JOINTS over a one-way UART at
 *  JR_CART_UART_BAUD (M4 joint_uart.c). The display ESP32-S3 hears the same
 *  broadcast and shows it; it can also forward over its console UART
 *  (JOINT_FORWARD_TO_STM32, off by default).
 *
 *  Keep this file BYTE-IDENTICAL in:
 *    ESP32C3_JointNode/include/joint_radio_proto.h
 *    ESP32C3_CartReceiver/include/joint_radio_proto.h
 *    ESP32_Display_JointRx/include/joint_radio_proto.h
 *    Common/Inc/joint_radio_proto.h (STM32)
 *
 *  Timing model: no clock sync. Every sample carries its age at the moment
 *  the node handed the packet to the radio, so sample time on the receiver is
 *      t_sample = t_arrival - link_latency - age_us
 *  where link_latency is fixed and measured once. Ages are short intervals
 *  (at most a few ms), so crystal drift between the boards (20 to 50 ppm)
 *  adds well under 1 us of error.
 */
#ifndef JOINT_RADIO_PROTO_H
#define JOINT_RADIO_PROTO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define JR_MAGIC          0x4Au   /* 'J' */
#define JR_VERSION        1u
#define JR_CHANNEL        13      /* 2.4 GHz Wi-Fi channel, same on every board. 13: on the bench
                                     (2026-12-15) channels 1, 6 and 11 held packets up 10-20 ms
                                     (busy Wi-Fi), 13 about 3 ms. Allowed in the UK and EU. */
#define JR_SAMPLE_HZ      1000u
#define JR_NSAMP          3u      /* newest sample plus the two before it */
#define JR_COUNTS_PER_REV 16384u  /* AS5047P, 14 bit */
#define JR_CART_UART_BAUD 2000000u  /* base receiver -> STM32 USART6, one way;
                                       exact on both (C3 80 MHz / 40,
                                       STM32 100 MHz / 50) */

/* JrSample_t.raw[]: bits 13..0 are the angle in counts (ANGLECOM, with
 * dynamic angle error compensation). The two top bits are flags. */
#define JR_RAW_MASK       0x3FFFu
#define JR_RAW_WEAK       0x4000u /* MAGH or MAGL: field out of range, angle
                                     still produced but less accurate */
#define JR_RAW_BAD        0x8000u /* no valid angle in this sample: parity
                                     or error flag on the reply, offset loop
                                     not settled (LF = 0), CORDIC overflow,
                                     or no sensor answering */

/* JrPacket_t.diag[]: per sensor. Bits 0..3 are the latest DIAAGC state,
 * bits 4..7 are events seen while taking this sample. */
#define JR_DIAG_LF        0x01u   /* offset loop finished (1 = good) */
#define JR_DIAG_COF       0x02u   /* CORDIC overflow */
#define JR_DIAG_MAGH      0x04u   /* field too strong */
#define JR_DIAG_MAGL      0x08u   /* field too weak */
#define JR_DIAG_FRERR     0x10u   /* ERRFL: framing error */
#define JR_DIAG_INVCOMM   0x20u   /* ERRFL: invalid command */
#define JR_DIAG_PARERR    0x40u   /* ERRFL: sensor saw a command parity error */
#define JR_DIAG_RXPAR     0x80u   /* node saw a reply with bad parity */

typedef struct __attribute__((packed)) {
    uint16_t age_us;    /* time from this sample to esp_now_send(), saturates */
    uint16_t raw[2];    /* [0] joint 2, [1] joint 3; see JR_RAW_* */
} JrSample_t;

typedef struct __attribute__((packed)) {
    uint8_t    magic;       /* JR_MAGIC */
    uint8_t    version;     /* JR_VERSION */
    uint8_t    diag[2];     /* JR_DIAG_* for joint 2, joint 3 */
    uint8_t    agc[2];      /* AS5047P AGC, 0..255; mid-range is healthy */
    uint8_t    send_fail;   /* wrapping count of esp_now_send() errors */
    uint8_t    _pad;
    uint32_t   seq;         /* sample index of s[0]; s[k] is seq - k */
    uint32_t   t_send_us;   /* node clock at esp_now_send(), low 32 bits */
    JrSample_t s[JR_NSAMP]; /* newest first */
} JrPacket_t;

/* esp_link UART frame from the display to the STM32 (type below).
 * Not in esp_link_proto.h on purpose: that file must stay byte-identical
 * with the STM32's copy, which does not know this type yet. */
#define ESPLINK_TYPE_JOINTS  0x30u

typedef struct __attribute__((packed)) {
    JrPacket_t pkt;         /* as received over the radio */
    uint16_t   fwd_us;      /* display: radio receive to UART write; add it
                               to every age */
    int8_t     rssi_dbm;
    uint8_t    _pad;
} JrForward_t;

#if defined(__cplusplus)
static_assert(sizeof(JrSample_t)  == 6,  "JrSample_t size");
static_assert(sizeof(JrPacket_t)  == 34, "JrPacket_t size");
static_assert(sizeof(JrForward_t) == 38, "JrForward_t size");
#elif defined(__GNUC__)
_Static_assert(sizeof(JrSample_t)  == 6,  "JrSample_t size");
_Static_assert(sizeof(JrPacket_t)  == 34, "JrPacket_t size");
_Static_assert(sizeof(JrForward_t) == 38, "JrForward_t size");
#endif

#ifdef __cplusplus
}
#endif

#endif /* JOINT_RADIO_PROTO_H */
