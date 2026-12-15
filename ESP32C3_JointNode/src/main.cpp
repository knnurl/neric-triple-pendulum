/**
 * main.cpp: joints 2 and 3 radio node (Seeed XIAO ESP32C3 on link 2).
 *
 *  A hardware timer ticks at 1 kHz. Each tick, a top-priority task reads
 *  both AS5047Ps over SPI and broadcasts one ESP-NOW packet holding the
 *  newest sample and the two before it (joint_radio_proto.h). One lost
 *  packet costs nothing, because the next one repeats its samples. No ACK
 *  and no retries: a late sample is worth less than the next one.
 *
 *  Wiring (XIAO pad = GPIO). Both sensor boards run at 3.3 V.
 *    D8  = GPIO8   SCK   -> CLK  of both AS5047Ps
 *    D9  = GPIO9   MISO  <- MISO of both (tri-state while CSn is high)
 *    D10 = GPIO10  MOSI  -> MOSI of both
 *    D1  = GPIO3   CS    -> CSn  joint 2
 *    D2  = GPIO4   CS    -> CSn  joint 3
 *    3V3, GND            -> both boards
 *  GPIO2, 8 and 9 are strapping pins. Only 8 and 9 are used, as bus lines
 *  the sensors leave alone at reset, so the board still boots normally.
 *
 *  USB serial prints one status line a second (115200, any rate works).
 */
#include <Arduino.h>
#include <SPI.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include <driver/gpio.h>
#include <driver/gptimer.h>

#include "as5047p.h"
#include "joint_radio_proto.h"

/* ---- Pins and bus ------------------------------------------------------ */
static constexpr int kPinSck  = 8;
static constexpr int kPinMiso = 9;
static constexpr int kPinMosi = 10;
static constexpr int kPinCs[2] = {3, 4};   /* joint 2, joint 3 */

/* The AS5047P allows 10 MHz. 4 MHz leaves margin for the ~300 mm run down
 * link 2 to the joint 3 board; two sensors still take under 50 us. */
static constexpr uint32_t kSpiHz = 4000000;

/* 6 Mbit/s OFDM: about 130 us on air per packet (13% of the channel at
 * 1 kHz). The 1 Mbit/s default would take about 1 ms, the whole channel.
 * 24 Mbit/s (50 us) was the first choice, but on the Super Mini boards it
 * lost 15% or more of packets on the bench, 6 Mbit/s about 5% (2026-12-15). */
static constexpr wifi_phy_rate_t kPhyRate = WIFI_PHY_RATE_6M;

/* The boards are ESP32-C3 Super Minis (chip antenna). Many transmit badly at
 * the default ~20 dBm; 8.5 dBm is the usual fix and plenty for 1-2 m. */
static constexpr wifi_power_t kTxPower = WIFI_POWER_8_5dBm;

static const uint8_t kBroadcast[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

/* ---- State ------------------------------------------------------------- */
static As5047p      s_enc[2];
static TaskHandle_t s_sample_task = nullptr;

/* Counters for the status line. Written by the sample task and the radio's
 * send callback, read and cleared by loop(), all under s_mux. */
struct Stats {
    uint32_t samples;
    uint32_t bad[2];
    uint32_t weak[2];
    uint32_t send_err;
    uint32_t period_min_us, period_max_us;
    uint32_t work_max_us;        /* tick to esp_now_send() returning */
    uint32_t sent_cb;
    uint32_t air_sum_us, air_max_us;   /* esp_now_send() to send callback */
    uint16_t raw[2];
    uint8_t  diag[2], agc[2];
};
static Stats        s_stats;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t s_last_send_us = 0;

static inline uint32_t now_us() { return (uint32_t)esp_timer_get_time(); }

static void stats_reset_locked()
{
    Stats keep = s_stats;
    s_stats = Stats{};
    s_stats.period_min_us = UINT32_MAX;
    for (int j = 0; j < 2; j++) {           /* last readings stay visible */
        s_stats.raw[j] = keep.raw[j];
        s_stats.diag[j] = keep.diag[j];
        s_stats.agc[j] = keep.agc[j];
    }
}

/* ---- Radio ------------------------------------------------------------- */
static void on_sent(const uint8_t *mac, esp_now_send_status_t status)
{
    (void)mac;
    (void)status;   /* broadcast: always "success", nobody ACKs */
    uint32_t dt = now_us() - s_last_send_us;
    portENTER_CRITICAL(&s_mux);
    s_stats.sent_cb++;
    s_stats.air_sum_us += dt;
    if (dt > s_stats.air_max_us) s_stats.air_max_us = dt;
    portEXIT_CRITICAL(&s_mux);
}

static bool radio_begin()
{
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
    WiFi.setSleep(false);                         /* no modem sleep */
    WiFi.setTxPower(kTxPower);
    esp_wifi_set_channel(JR_CHANNEL, WIFI_SECOND_CHAN_NONE);

    if (esp_now_init() != ESP_OK) return false;

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, kBroadcast, sizeof(kBroadcast));
    peer.channel = JR_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) return false;

    esp_now_rate_config_t rate = {};
    rate.phymode = WIFI_PHY_MODE_11G;
    rate.rate = kPhyRate;
    esp_err_t e = esp_now_set_peer_rate_config(kBroadcast, &rate);
    Serial.printf("ESP-NOW rate 6M, TX power 8.5 dBm: %s\n", esp_err_to_name(e));

    esp_now_register_send_cb(on_sent);
    return true;
}

/* ---- Sampling ---------------------------------------------------------- */
static bool IRAM_ATTR on_tick(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *)
{
    BaseType_t woken = pdFALSE;
    vTaskNotifyGiveFromISR(s_sample_task, &woken);
    return woken == pdTRUE;
}

static void sample_task(void *)
{
    struct Hist { uint32_t t_us; uint16_t raw[2]; };
    Hist     hist[JR_NSAMP] = {};
    uint32_t n_hist = 0;
    uint32_t seq = 0;
    uint8_t  send_fail = 0;
    uint32_t last_tick_us = 0;

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        uint32_t t_tick = now_us();

        uint16_t raw[2];
        uint8_t  diag[2], agc[2];
        s_enc[0].read(&raw[0], &diag[0], &agc[0]);
        uint32_t t_sample = now_us();             /* between the two sensors */
        s_enc[1].read(&raw[1], &diag[1], &agc[1]);

        for (uint32_t k = JR_NSAMP - 1; k > 0; k--) hist[k] = hist[k - 1];
        hist[0] = Hist{t_sample, {raw[0], raw[1]}};
        if (n_hist < JR_NSAMP) n_hist++;

        JrPacket_t p = {};
        p.magic = JR_MAGIC;
        p.version = JR_VERSION;
        for (int j = 0; j < 2; j++) {
            p.diag[j] = diag[j];
            p.agc[j] = agc[j];
        }
        p.send_fail = send_fail;
        p.seq = seq;

        uint32_t t_send = now_us();
        p.t_send_us = t_send;
        for (uint32_t k = 0; k < JR_NSAMP; k++) {
            if (k < n_hist) {
                uint32_t age = t_send - hist[k].t_us;
                p.s[k].age_us = (uint16_t)(age > 0xFFFFu ? 0xFFFFu : age);
                p.s[k].raw[0] = hist[k].raw[0];
                p.s[k].raw[1] = hist[k].raw[1];
            } else {
                p.s[k].age_us = 0xFFFFu;
                p.s[k].raw[0] = JR_RAW_BAD;
                p.s[k].raw[1] = JR_RAW_BAD;
            }
        }

        s_last_send_us = t_send;
        bool sent = (esp_now_send(kBroadcast, (const uint8_t *)&p, sizeof(p)) == ESP_OK);
        if (!sent) send_fail++;
        seq++;
        uint32_t t_done = now_us();

        uint32_t period = t_tick - last_tick_us;
        portENTER_CRITICAL(&s_mux);
        s_stats.samples++;
        for (int j = 0; j < 2; j++) {
            if (raw[j] & JR_RAW_BAD) s_stats.bad[j]++;
            if (raw[j] & JR_RAW_WEAK) s_stats.weak[j]++;
            s_stats.raw[j] = raw[j];
            s_stats.diag[j] = diag[j];
            s_stats.agc[j] = agc[j];
        }
        if (!sent) s_stats.send_err++;
        if (last_tick_us != 0) {
            if (period < s_stats.period_min_us) s_stats.period_min_us = period;
            if (period > s_stats.period_max_us) s_stats.period_max_us = period;
        }
        if (t_done - t_tick > s_stats.work_max_us) s_stats.work_max_us = t_done - t_tick;
        portEXIT_CRITICAL(&s_mux);
        last_tick_us = t_tick;
    }
}

static bool timer_begin()
{
    gptimer_handle_t timer = nullptr;
    gptimer_config_t cfg = {};
    cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    cfg.direction = GPTIMER_COUNT_UP;
    cfg.resolution_hz = 1000000;
    if (gptimer_new_timer(&cfg, &timer) != ESP_OK) return false;

    gptimer_event_callbacks_t cbs = {};
    cbs.on_alarm = on_tick;
    gptimer_alarm_config_t alarm = {};
    alarm.alarm_count = 1000000 / JR_SAMPLE_HZ;
    alarm.reload_count = 0;
    alarm.flags.auto_reload_on_alarm = true;

    return gptimer_register_event_callbacks(timer, &cbs, nullptr) == ESP_OK &&
           gptimer_set_alarm_action(timer, &alarm) == ESP_OK &&
           gptimer_enable(timer) == ESP_OK &&
           gptimer_start(timer) == ESP_OK;
}

/* ---- Status line ------------------------------------------------------- */
static void diag_text(char *buf, size_t n, uint8_t d)
{
    snprintf(buf, n, "%s%s%s%s%s%s%s%s", (d & JR_DIAG_LF) ? "" : " not-settled",
             (d & JR_DIAG_COF) ? " COF" : "", (d & JR_DIAG_MAGH) ? " MAGH" : "",
             (d & JR_DIAG_MAGL) ? " MAGL" : "", (d & JR_DIAG_FRERR) ? " FRERR" : "",
             (d & JR_DIAG_INVCOMM) ? " INVCOMM" : "", (d & JR_DIAG_PARERR) ? " PARERR" : "",
             (d & JR_DIAG_RXPAR) ? " rx-parity" : "");
}

static void print_status()
{
    portENTER_CRITICAL(&s_mux);
    Stats s = s_stats;
    stats_reset_locked();
    portEXIT_CRITICAL(&s_mux);

    Serial.printf("%6lus  %4lu/s  tick %lu..%lu us  work max %lu us  send err %lu  "
                  "air avg %lu max %lu us\n",
                  (unsigned long)(millis() / 1000), (unsigned long)s.samples,
                  (unsigned long)(s.period_min_us == UINT32_MAX ? 0 : s.period_min_us),
                  (unsigned long)s.period_max_us, (unsigned long)s.work_max_us,
                  (unsigned long)s.send_err,
                  (unsigned long)(s.sent_cb ? s.air_sum_us / s.sent_cb : 0),
                  (unsigned long)s.air_max_us);
    for (int j = 0; j < 2; j++) {
        char d[96];
        diag_text(d, sizeof(d), s.diag[j]);
        uint16_t r = s.raw[j];
        Serial.printf("        J%d  %s %7.2f deg  agc %3u  bad %lu  weak %lu %s\n", j + 2,
                      (r & JR_RAW_BAD) ? "BAD" : "ok ",
                      (r & JR_RAW_MASK) * (360.0f / JR_COUNTS_PER_REV), s.agc[j],
                      (unsigned long)s.bad[j], (unsigned long)s.weak[j], d);
    }
}

/* ---- Arduino entry ----------------------------------------------------- */
void setup()
{
    Serial.begin(115200);
    /* Keep the core's default 100 ms TX timeout. setTxTimeoutMs(0) left the
     * native USB serial silent for good when no host was reading at boot
     * (seen on the XIAO, 2026-12-12). Printing happens only in loop(), the
     * lowest priority, so a blocked write can never delay sampling. */
    delay(300);
    Serial.println("\n--- Joint node (XIAO ESP32C3): joints 2 and 3 over ESP-NOW ---");

    SPI.begin(kPinSck, kPinMiso, kPinMosi, -1);
    gpio_pullup_en((gpio_num_t)kPinMiso);   /* absent sensor reads all ones */
    for (int j = 0; j < 2; j++) s_enc[j].begin(&SPI, kPinCs[j], kSpiHz);

    if (!radio_begin()) {
        Serial.println("FATAL: ESP-NOW init failed, restarting in 2 s");
        delay(2000);
        ESP.restart();
    }
    Serial.printf("MAC %s  channel %d  %u Hz  packet %u bytes\n",
                  WiFi.macAddress().c_str(), JR_CHANNEL, JR_SAMPLE_HZ,
                  (unsigned)sizeof(JrPacket_t));

    portENTER_CRITICAL(&s_mux);
    stats_reset_locked();
    portEXIT_CRITICAL(&s_mux);

    xTaskCreate(sample_task, "jr_sample", 4096, nullptr, configMAX_PRIORITIES - 1,
                &s_sample_task);
    if (!timer_begin()) {
        Serial.println("FATAL: 1 kHz timer failed, restarting in 2 s");
        delay(2000);
        ESP.restart();
    }
}

void loop()
{
    static uint32_t next_ms = millis() + 1000;
    if ((int32_t)(millis() - next_ms) >= 0) {
        next_ms = millis() + 1000;    /* no catch-up burst after a stall */
        print_status();
    }
    delay(20);
}
