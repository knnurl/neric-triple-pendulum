/**
 ******************************************************************************
 * @file    joint_link.h
 * @brief   Joints 2 + 3 from the display (esp_link frame 0x30) into g_shared.
 *
 * The link 2 node (XIAO ESP32C3) samples both AS5047Ps at 1 kHz and
 * broadcasts each sample with the two before it. The display ESP32 forwards
 * every packet over USART2 as ESPLINK_TYPE_JOINTS (JrForward_t,
 * joint_radio_proto.h). This module turns each frame into samples with
 * their own timestamps on the shared clock and publishes them to
 * g_shared.joint_ring[] for the M7.
 *
 * Sample time, working back from the end of the frame's last byte:
 *   t_sample = t_frame_end
 *            - JOINT_UART_FRAME_US     (43 bytes on the wire, 921600 baud)
 *            - fwd_us                  (display: radio receive -> UART write)
 *            - JOINT_RADIO_LATENCY_US  (node esp_now_send() -> display receive)
 *            - age_us                  (node: sample -> esp_now_send())
 * Only the radio latency is not measured per packet.
 *
 * No HAL: unit-tested on the PC (tools/joint_link_sim/m4_joint_test.c).
 ******************************************************************************
 */
#ifndef JOINT_LINK_H
#define JOINT_LINK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Node esp_now_send() to the display's receive callback. NOT MEASURED YET:
 * 300 us is an estimate (about 100 us on air at 24 Mbit/s plus the two Wi-Fi
 * stacks). To measure it, put the joint 1 encoder (wired, no delay) and a
 * radio encoder on the same turning shaft and fit the time offset between
 * the two angle streams; set this to the result. */
#ifndef JOINT_RADIO_LATENCY_US
#define JOINT_RADIO_LATENCY_US  300u
#endif

/* A frame up to this many samples behind the last is a late copy and is
 * dropped; further behind means the node restarted. Same rule as the
 * display's receiver. */
#define JOINT_STALE_WINDOW      8

/* Forget the node's sequence (after a UART restart, for instance). */
void JointLink_Reset(void);

/* One ESPLINK_TYPE_JOINTS payload. t_end_us: SharedClock_Us() at the end of
 * the frame's last (CRC) byte. Returns the number of new samples published,
 * or -1 if the frame was rejected. Not reentrant: call from one task. */
int JointLink_OnFrame(const uint8_t *payload, uint8_t len, uint32_t t_end_us);

#ifdef __cplusplus
}
#endif

#endif /* JOINT_LINK_H */
