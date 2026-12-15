/**
 * joint_rx.h: ESP-NOW receiver for the link 2 joint node (joints 2 and 3).
 *
 *  JointRx_Begin() puts the radio on JR_CHANNEL with power saving off and
 *  registers the receive callback. The callback runs in the Wi-Fi task on
 *  core 0: it checks the packet, updates the link statistics and, when
 *  JOINT_FORWARD_TO_STM32 is 1, queues the packet for a core-0 task that
 *  writes it to the STM32 UART as ESPLINK_TYPE_JOINTS. LVGL runs on core 1
 *  and only reads snapshots, so the display never holds up the angles.
 *
 *  Which node: with JOINT_NODE_MAC set (the default), only that node's
 *  packets are accepted and others are counted as foreign. Set it to all
 *  zeros to lock onto the first node heard instead; the receiver then
 *  changes node only after the current one has been silent for a second.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "joint_radio_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Forward every packet to the STM32 as esp_link frame 0x30.
 * The base receiver XIAO (ESP32C3_CartReceiver) builds this file with 1: it
 * is the joints' path to the STM32 (USART6, 2 Mbaud). The display leaves it
 * at 0 and only shows the joints; set 1 there only to run without the cart
 * receiver (then the joints share the display's console UART, 921600).
 * Needs M4 firmware with CM4/Core/Src/joint_link.c (2026-12-12 on): older
 * firmware answers each 0x30 with a BAD_TYPE ACK, which at 1 kHz kept its TX
 * line 15 % busy and dropped 8 to 15 % of its telemetry in the simulation. */
#ifndef JOINT_FORWARD_TO_STM32
#define JOINT_FORWARD_TO_STM32 0
#endif

/* The link 2 node's MAC, as its boot line prints it; all zeros takes the
 * first node heard. Node since 2026-12-15: the ESP32-C3 Super Mini
 * 3C:DC:75:3B:82:18 (A8:46:74:DD:EC:08, the first node, is now the base
 * receiver). */
#ifndef JOINT_NODE_MAC
#define JOINT_NODE_MAC { 0x3C, 0xDC, 0x75, 0x3B, 0x82, 0x18 }
#endif

/* No packet for this long counts as an outage: the same 10 ms after which
 * the controller is to make its controlled cart stop. */
#define JOINT_RX_OUTAGE_US  10000u

typedef struct {
    bool       have;              /* a packet has arrived since boot */
    bool       fresh;             /* latest packet younger than the outage time */
    uint32_t   since_last_ms;
    JrPacket_t last;
    int8_t     rssi_dbm;
    uint8_t    node_mac[6];

    /* Last complete one-second window. */
    uint32_t   win_rx;            /* packets received */
    uint32_t   win_lost;          /* packets missing (sequence gaps) */
    uint32_t   win_lost_samples;  /* samples missing even after the repeats */
    uint32_t   win_gap_max_us;    /* longest time between two packets */
    uint32_t   win_spread_us;     /* max - min of (arrival - node send time):
                                     delivery jitter plus up to ~50 us of
                                     crystal drift over the second */
    uint32_t   win_age_max_us;    /* node: newest sample to send */
    uint32_t   win_bad;           /* wrong size, magic or version */

    /* Since boot. */
    uint32_t   tot_rx, tot_lost, tot_lost_samples;
    uint32_t   tot_outages;       /* gaps of JOINT_RX_OUTAGE_US or more */
    uint32_t   tot_gap_max_us;
    uint32_t   node_changes;      /* restarts of the node, or a new node */
    uint32_t   tot_foreign;       /* packets from another node, ignored */
    uint32_t   fwd_drops;         /* forward queue full */
} JointRxView;

void JointRx_Begin(void);

/* Snapshot for the UI. Safe from any task; never blocks the radio. */
void JointRx_GetView(JointRxView *out);

/* Close the one-second window and print one log line. Call once a second. */
void JointRx_EverySecond(void);

#ifdef __cplusplus
}
#endif
