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
 *  The receiver locks onto the first node it hears and changes to another
 *  only after the current one has been silent for a second, so a powered
 *  spare node cannot interleave its packets.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "joint_radio_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Forward every packet to the STM32 over the esp_link UART as frame 0x30.
 * Needs M4 firmware with CM4/Core/Src/joint_link.c (2026-12-12 on). Older M4
 * firmware answers each unknown frame with a BAD_TYPE ACK: in the simulation
 * ("tools/joint_link_sim/run.sh current") that kept its TX line 15 % busy,
 * dropped 8 to 15 % of its telemetry frames (two runs) and buried real command ACKs under
 * ~900 BAD_TYPE a second. Set to 0 if the STM32 runs older firmware. */
#ifndef JOINT_FORWARD_TO_STM32
#define JOINT_FORWARD_TO_STM32 1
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
