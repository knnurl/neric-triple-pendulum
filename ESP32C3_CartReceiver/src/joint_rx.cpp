/**
 * joint_rx.cpp: see joint_rx.h.
 */
#include "joint_rx.h"
#include "uart_link.h"

#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_timer.h>
#include <esp_wifi.h>
#include <string.h>

static constexpr uint32_t kNodeSwitchSilenceUs = 1000000;   /* see joint_rx.h */
static const uint8_t      kNodeMac[6] = JOINT_NODE_MAC;
static const bool         kNodePinned = (kNodeMac[0] | kNodeMac[1] | kNodeMac[2] |
                                         kNodeMac[3] | kNodeMac[4] | kNodeMac[5]) != 0;
/* A packet up to this many samples behind the last one is a late copy and is
 * dropped; further behind means the node restarted and its sequence reset. */
static constexpr int32_t  kStaleSeqWindow = 8;

struct Window {
    uint32_t rx, lost, lost_samples, gap_max_us, age_max_us, bad;
    bool     off_init;
    int32_t  off_ref, off_min, off_max;   /* arrival - node send time, relative */
};

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static JointRxView  s_v;            /* published state; win_* set once a second */
static Window       s_w;            /* window being filled */
static uint32_t     s_last_rx_us = 0;
static uint32_t     s_last_seq = 0;

static inline uint32_t now_us() { return (uint32_t)esp_timer_get_time(); }

/* ---- Forwarding to the STM32 ------------------------------------------ */
#if JOINT_FORWARD_TO_STM32
struct FwdItem {
    JrPacket_t pkt;
    uint32_t   t_rx_us;
    int8_t     rssi;
};
static QueueHandle_t s_fwd_q = nullptr;

static void fwd_task(void *)
{
    FwdItem it;
    for (;;) {
        if (xQueueReceive(s_fwd_q, &it, portMAX_DELAY) != pdTRUE) continue;
        JrForward_t f;
        f.pkt = it.pkt;
        uint32_t dt = now_us() - it.t_rx_us;
        f.fwd_us = (uint16_t)(dt > 0xFFFFu ? 0xFFFFu : dt);
        f.rssi_dbm = it.rssi;
        f._pad = 0;
        UartLink_SendJoints(&f);
    }
}
#endif

/* ---- Receive (Wi-Fi task, core 0): keep it short ----------------------- */
static void on_recv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    uint32_t t = now_us();

    if (len != (int)sizeof(JrPacket_t) || data[0] != JR_MAGIC || data[1] != JR_VERSION) {
        portENTER_CRITICAL(&s_mux);
        s_w.bad++;
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    JrPacket_t p;
    memcpy(&p, data, sizeof(p));
    int8_t rssi = info->rx_ctrl ? (int8_t)info->rx_ctrl->rssi : 0;

    portENTER_CRITICAL(&s_mux);
    if (kNodePinned && memcmp(info->src_addr, kNodeMac, 6) != 0) {
        s_v.tot_foreign++;                   /* not our node */
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    bool same_node = s_v.have && memcmp(info->src_addr, s_v.node_mac, 6) == 0;
    if (s_v.have && !same_node && (t - s_last_rx_us) < kNodeSwitchSilenceUs) {
        s_v.tot_foreign++;                   /* a second node while ours talks */
        portEXIT_CRITICAL(&s_mux);
        return;
    }
    if (!same_node) {
        if (s_v.have) s_v.node_changes++;
        memcpy(s_v.node_mac, info->src_addr, 6);
    } else {
        int32_t d = (int32_t)(p.seq - s_last_seq);
        if (d <= 0 && d >= -kStaleSeqWindow) {
            portEXIT_CRITICAL(&s_mux);       /* duplicate or a late old copy */
            return;
        }
        if (d < 0) {
            s_v.node_changes++;              /* node restarted, sequence reset */
        } else if (d > 1) {
            uint32_t missing = (uint32_t)d - 1;
            uint32_t unrecovered = missing > (JR_NSAMP - 1) ? missing - (JR_NSAMP - 1) : 0;
            s_w.lost += missing;
            s_w.lost_samples += unrecovered;
            s_v.tot_lost += missing;
            s_v.tot_lost_samples += unrecovered;
        }
        uint32_t gap = t - s_last_rx_us;
        if (gap > s_w.gap_max_us) s_w.gap_max_us = gap;
        if (gap > s_v.tot_gap_max_us) s_v.tot_gap_max_us = gap;
        if (gap >= JOINT_RX_OUTAGE_US) s_v.tot_outages++;
    }

    s_last_rx_us = t;
    s_last_seq = p.seq;
    s_v.have = true;
    s_v.last = p;
    s_v.rssi_dbm = rssi;
    s_v.tot_rx++;
    s_w.rx++;
    if (p.s[0].age_us > s_w.age_max_us) s_w.age_max_us = p.s[0].age_us;

    int32_t off = (int32_t)(t - p.t_send_us);
    if (!s_w.off_init) {
        s_w.off_init = true;
        s_w.off_ref = off;
        s_w.off_min = 0;
        s_w.off_max = 0;
    } else {
        int32_t rel = off - s_w.off_ref;
        if (rel < s_w.off_min) s_w.off_min = rel;
        if (rel > s_w.off_max) s_w.off_max = rel;
    }
    portEXIT_CRITICAL(&s_mux);

#if JOINT_FORWARD_TO_STM32
    FwdItem it = {p, t, rssi};
    if (xQueueSend(s_fwd_q, &it, 0) != pdTRUE) {
        portENTER_CRITICAL(&s_mux);
        s_v.fwd_drops++;
        portEXIT_CRITICAL(&s_mux);
    }
#endif
}

/* ---- Public ------------------------------------------------------------ */
void JointRx_Begin(void)
{
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.setSleep(false);                    /* modem sleep would drop packets */
    esp_wifi_set_channel(JR_CHANNEL, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) {
        Serial.println("Joint radio: ESP-NOW init failed, no joints 2 and 3");
        return;
    }
#if JOINT_FORWARD_TO_STM32
    s_fwd_q = xQueueCreate(4, sizeof(FwdItem));
    xTaskCreatePinnedToCore(fwd_task, "jr_fwd", 4096, nullptr, configMAX_PRIORITIES - 3,
                            nullptr, 0);
#endif
    esp_now_register_recv_cb(on_recv);
    Serial.printf("Joint radio: listening on channel %d (this board %s), forward to STM32 %s\n",
                  JR_CHANNEL, WiFi.macAddress().c_str(), JOINT_FORWARD_TO_STM32 ? "on" : "off");
}

void JointRx_GetView(JointRxView *out)
{
    uint32_t t = now_us();
    portENTER_CRITICAL(&s_mux);
    *out = s_v;
    uint32_t last = s_last_rx_us;
    portEXIT_CRITICAL(&s_mux);

    uint32_t since = t - last;
    out->since_last_ms = out->have ? since / 1000u : 0;
    out->fresh = out->have && since < JOINT_RX_OUTAGE_US;
}

static void joint_text(char *buf, size_t n, const JointRxView *v, int j)
{
    uint16_t r = v->last.s[0].raw[j];
    uint8_t  d = v->last.diag[j];
    snprintf(buf, n, "J%d %s %7.2f deg agc %3u%s%s%s%s", j + 2,
             (r & JR_RAW_BAD) ? "BAD" : "ok ", (r & JR_RAW_MASK) * (360.0f / JR_COUNTS_PER_REV),
             v->last.agc[j], (d & JR_DIAG_LF) ? "" : " not-settled",
             (d & JR_DIAG_COF) ? " COF" : "", (d & JR_DIAG_MAGH) ? " MAGH" : "",
             (d & JR_DIAG_MAGL) ? " MAGL" : "");
}

void JointRx_EverySecond(void)
{
    portENTER_CRITICAL(&s_mux);
    Window w = s_w;
    s_w = Window{};
    s_v.win_rx = w.rx;
    s_v.win_lost = w.lost;
    s_v.win_lost_samples = w.lost_samples;
    s_v.win_gap_max_us = w.gap_max_us;
    s_v.win_spread_us = w.off_init ? (uint32_t)(w.off_max - w.off_min) : 0;
    s_v.win_age_max_us = w.age_max_us;
    s_v.win_bad = w.bad;
    portEXIT_CRITICAL(&s_mux);

    JointRxView v;
    JointRx_GetView(&v);
    unsigned long up_s = millis() / 1000;
    if (!v.have) {
        Serial.printf("jr %6lus  waiting for the joint node on channel %d  (bad packets %lu)\n",
                      up_s, JR_CHANNEL, (unsigned long)v.win_bad);
        return;
    }
    char j2[64], j3[64];
    joint_text(j2, sizeof(j2), &v, 0);
    joint_text(j3, sizeof(j3), &v, 1);
    Serial.printf("jr %6lus  %4lu/s  lost %lu (samples %lu)  gap max %.1f ms  spread %lu us  "
                  "age %lu us  rssi %d  |  %s  |  %s  |  boot: lost %lu (samples %lu)  "
                  "outages %lu  gap max %.1f ms  node changes %lu  foreign %lu  fwd drops %lu\n",
                  up_s, (unsigned long)v.win_rx, (unsigned long)v.win_lost,
                  (unsigned long)v.win_lost_samples, v.win_gap_max_us / 1000.0f,
                  (unsigned long)v.win_spread_us, (unsigned long)v.win_age_max_us, v.rssi_dbm,
                  j2, j3, (unsigned long)v.tot_lost, (unsigned long)v.tot_lost_samples,
                  (unsigned long)v.tot_outages, v.tot_gap_max_us / 1000.0f,
                  (unsigned long)v.node_changes, (unsigned long)v.tot_foreign,
                  (unsigned long)v.fwd_drops);
}
