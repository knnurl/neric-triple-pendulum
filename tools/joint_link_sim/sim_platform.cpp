/**
 * sim_platform.cpp: host simulation of the joints 2 + 3 radio link.
 *
 *  Runs the real firmware sources on the PC, unchanged:
 *    node    ESP32C3_JointNode/src/main.cpp, as5047p.cpp
 *    display ESP32_Display_JointRx/src/joint_rx.cpp (forwarding on), uart_link.cpp
 *  against:
 *    - two register-level AS5047Ps (even parity, replies one frame late,
 *      EF/ERRFL, DIAAGC with LF/MAGL/AGC), joint 2 swinging
 *      150 + 100 sin(pi t) deg and joint 3 turning at 4 rev/s
 *    - a radio with 350..500 us latency, 1 % random loss, scheduled bursts,
 *      a 25 ms outage, a foreign node, a malformed packet and a duplicate
 *    - the simulated STM32 (tools/esp_link_sim.py) over TCP in place of USART2.
 *  Each board has its own clock: the node's runs 40 ppm fast with an offset.
 *  Real time: the node ticks at 1 kHz on the host clock.
 *
 *  At the end it checks the display's counters against what the radio did,
 *  prints CHECK lines and exits non-zero on any failure.
 */
#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <timeapi.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <queue>
#include <thread>
#include <vector>

#include "Arduino.h"
#include "HardwareSerial.h"
#include "SPI.h"
#include "WiFi.h"
#include "driver/gpio.h"
#include "driver/gptimer.h"
#include "esp_now.h"
#include "esp_timer.h"

#include "../../ESP32_Display_JointRx/src/joint_rx.h"
#include "../../ESP32_Display_JointRx/src/uart_link.h"

/* ======================================================================
 *  Clocks: host QPC, and one clock per simulated board
 * ==================================================================== */
enum Board { HOST = 0, NODE = 1, DISP = 2 };
static thread_local int g_board = HOST;

static int64_t qpc_us()
{
    static int64_t f = [] { LARGE_INTEGER q; QueryPerformanceFrequency(&q); return q.QuadPart; }();
    LARGE_INTEGER c;
    QueryPerformanceCounter(&c);
    return c.QuadPart / f * 1000000 + c.QuadPart % f * 1000000 / f;
}
static int64_t board_us(int b)
{
    int64_t h = qpc_us();
    return (b == NODE) ? h + h * 40 / 1000000 + 987654321 : h;   /* node: +40 ppm, offset */
}
static int64_t g_t0_us[3];
static int64_t g_start_host_us;
static double  since_start_s() { return (qpc_us() - g_start_host_us) / 1e6; }

int64_t  esp_timer_get_time(void) { return board_us(g_board); }
uint32_t millis(void) { return (uint32_t)((board_us(g_board) - g_t0_us[g_board]) / 1000); }
void     delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }
void     delayMicroseconds(uint32_t us)
{
    int64_t end = qpc_us() + us;
    while (qpc_us() < end) {}
}

/* ======================================================================
 *  Serial, ESP, misc
 * ==================================================================== */
LogSerial Serial("host");
LogSerial g_node_serial("node");
LogSerial g_disp_serial("disp");
EspClass  ESP;
WiFiClass WiFi;
SPIClass  SPI;

void LogSerial::emit(const char *s)
{
    std::lock_guard<std::mutex> lk(mtx_);
    for (; *s; s++) {
        if (*s == '\n') {
            std::printf("%s| %s\n", tag_, line_.c_str());
            std::fflush(stdout);
            line_.clear();
        } else {
            line_ += *s;
        }
    }
}
int LogSerial::printf(const char *fmt, ...)
{
    char buf[1024];
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    emit(buf);
    return n;
}
void LogSerial::println(const char *s) { emit(s); emit("\n"); }
void LogSerial::print(const char *s) { emit(s); }
void EspClass::restart() { std::printf("ESP.restart() called: firmware gave up\n"); std::_Exit(3); }
const char *esp_err_to_name(esp_err_t e) { return e == ESP_OK ? "ESP_OK" : "ESP_FAIL"; }

static const uint8_t kNodeMac[6]    = {0x02, 0x4A, 0x00, 0x00, 0x00, 0x02};
static const uint8_t kForeignMac[6] = {0x02, 0x4A, 0x00, 0x00, 0x00, 0x99};
String WiFiClass::macAddress()
{
    char b[24];
    if (g_board == NODE)
        snprintf(b, sizeof(b), "%02X:%02X:%02X:%02X:%02X:%02X", kNodeMac[0], kNodeMac[1],
                 kNodeMac[2], kNodeMac[3], kNodeMac[4], kNodeMac[5]);
    else
        snprintf(b, sizeof(b), "02:D1:5B:00:00:01");
    return b;
}
esp_err_t esp_wifi_set_channel(uint8_t, wifi_second_chan_t) { return ESP_OK; }

/* ======================================================================
 *  FreeRTOS subset: tasks are threads, notifications are counters
 * ==================================================================== */
struct SimTask {
    std::mutex              m;
    std::condition_variable cv;
    uint32_t                count = 0;
};
static thread_local SimTask *g_self = nullptr;

BaseType_t xTaskCreatePinnedToCore(void (*fn)(void *), const char *, uint32_t, void *arg,
                                   UBaseType_t, TaskHandle_t *out, int)
{
    SimTask *t = new SimTask;
    if (out) *out = t;
    int board = g_board;
    std::thread([=] { g_board = board; g_self = t; fn(arg); }).detach();
    return pdTRUE;
}
BaseType_t xTaskCreate(void (*fn)(void *), const char *n, uint32_t s, void *arg, UBaseType_t p,
                       TaskHandle_t *out)
{
    return xTaskCreatePinnedToCore(fn, n, s, arg, p, out, 0);
}
uint32_t ulTaskNotifyTake(BaseType_t clear, TickType_t)
{
    std::unique_lock<std::mutex> lk(g_self->m);
    g_self->cv.wait(lk, [] { return g_self->count > 0; });
    uint32_t r = g_self->count;
    g_self->count = clear ? 0 : r - 1;
    return r;
}
void vTaskNotifyGiveFromISR(TaskHandle_t t, BaseType_t *woken)
{
    { std::lock_guard<std::mutex> lk(t->m); t->count++; }
    t->cv.notify_one();
    if (woken) *woken = pdFALSE;
}

struct SimQueue {
    std::mutex                        m;
    std::condition_variable           cv;
    std::deque<std::vector<uint8_t>>  q;
    size_t                            cap, item;
};
QueueHandle_t xQueueCreate(UBaseType_t len, UBaseType_t item)
{
    SimQueue *q = new SimQueue;
    q->cap = len;
    q->item = item;
    return q;
}
BaseType_t xQueueSend(QueueHandle_t q, const void *item, TickType_t)
{
    {
        std::lock_guard<std::mutex> lk(q->m);
        if (q->q.size() >= q->cap) return pdFALSE;
        const uint8_t *p = (const uint8_t *)item;
        q->q.emplace_back(p, p + q->item);
    }
    q->cv.notify_one();
    return pdTRUE;
}
BaseType_t xQueueReceive(QueueHandle_t q, void *item, TickType_t)
{
    std::unique_lock<std::mutex> lk(q->m);
    q->cv.wait(lk, [q] { return !q->q.empty(); });
    memcpy(item, q->q.front().data(), q->item);
    q->q.pop_front();
    return pdTRUE;
}

/* ======================================================================
 *  GPTimer: a spinning thread on the node's clock
 * ==================================================================== */
struct SimGptimer {
    gptimer_alarm_cb_t cb = nullptr;
    void              *user = nullptr;
    uint64_t           period = 1000;
};
esp_err_t gptimer_new_timer(const gptimer_config_t *, gptimer_handle_t *ret)
{
    *ret = new SimGptimer;
    return ESP_OK;
}
esp_err_t gptimer_register_event_callbacks(gptimer_handle_t t, const gptimer_event_callbacks_t *c,
                                           void *user)
{
    t->cb = c->on_alarm;
    t->user = user;
    return ESP_OK;
}
esp_err_t gptimer_set_alarm_action(gptimer_handle_t t, const gptimer_alarm_config_t *a)
{
    t->period = a->alarm_count;
    return ESP_OK;
}
esp_err_t gptimer_enable(gptimer_handle_t) { return ESP_OK; }
esp_err_t gptimer_start(gptimer_handle_t t)
{
    std::thread([t] {
        g_board = NODE;
        SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
        int64_t next = board_us(NODE) + (int64_t)t->period;
        gptimer_alarm_event_data_t ev = {};
        for (;;) {
            while (board_us(NODE) < next) {}
            t->cb(t, &ev, t->user);
            next += (int64_t)t->period;
        }
    }).detach();
    return ESP_OK;
}

/* ======================================================================
 *  Pins, SPI and the two simulated AS5047Ps
 * ==================================================================== */
static int  g_pin[64];
static bool g_miso_pullup = false;
void      pinMode(int, int) {}
void      digitalWrite(int pin, int level) { g_pin[pin] = level; }
esp_err_t gpio_pullup_en(gpio_num_t pin) { if (pin == 9) g_miso_pullup = true; return ESP_OK; }
void      SPIClass::begin(int8_t, int8_t, int8_t, int8_t) {}

static double truth_deg(int joint, double host_s)
{
    if (joint == 0) return 150.0 + 100.0 * sin(2 * M_PI * 0.5 * host_s);
    return fmod(1440.0 * host_s, 360.0);
}

struct SimSensor {
    int      joint, cs;
    uint16_t pipe = 0;        /* reply for the next frame */
    uint8_t  errfl = 0;
    int64_t  settled_at_us = 0;
    std::atomic<bool> present{true}, weak{false}, flip_next_angle{false};
    std::atomic<int>  flips{0};
};
static SimSensor g_sensor[2] = {};

static uint16_t with_parity(uint16_t w) { return (__builtin_popcount(w) & 1) ? (w | 0x8000) : w; }

uint16_t SPIClass::transfer16(uint16_t cmd)
{
    SimSensor *s = nullptr;
    int selected = 0;
    for (auto &x : g_sensor)
        if (g_pin[x.cs] == LOW) { s = &x; selected++; }
    if (selected != 1 || !s->present) return g_miso_pullup ? 0xFFFF : 0x0000;

    uint16_t reply = s->pipe;
    bool angle_reply = false;
    if (__builtin_popcount(cmd) & 1) {
        s->errfl |= 0x04;                                   /* PARERR */
        s->pipe = with_parity(0x4000);
    } else if (cmd & 0x4000) {
        uint16_t addr = cmd & 0x3FFF, v = 0;
        int64_t now = qpc_us();
        if (addr == 0x3FFF || addr == 0x3FFE) {
            double a = truth_deg(s->joint, now / 1e6);
            v = (uint16_t)((int64_t)llround(a / 360.0 * 16384.0) & 0x3FFF);
        } else if (addr == 0x3FFC) {
            bool lf = now >= s->settled_at_us;
            v = (uint16_t)((lf ? 0x100 : 0) | (s->weak ? (0x800 | 0xFF) : 72));
        } else if (addr == 0x0001) {
            v = s->errfl;
            s->errfl = 0;
        } else if (addr != 0) {
            s->errfl |= 0x02;                               /* INVCOMM */
        }
        s->pipe = with_parity((uint16_t)(v | (s->errfl ? 0x4000 : 0)));
    } else {
        s->pipe = with_parity(0);
    }
    /* Inject one flipped bit on an angle reply (frame 2 carries the angle). */
    angle_reply = (cmd == 0xFFFC || cmd == 0x4001);
    if (angle_reply && s->flip_next_angle.exchange(false)) {
        reply ^= 0x0008;
        s->flips++;
    }
    return reply;
}

/* ======================================================================
 *  Radio: latency, jitter, loss, and the scripted events
 * ==================================================================== */
static esp_now_send_cb_t g_send_cb = nullptr;
static esp_now_recv_cb_t g_recv_cb = nullptr;
esp_err_t esp_now_init(void) { return ESP_OK; }
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *) { return ESP_OK; }
esp_err_t esp_now_set_peer_rate_config(const uint8_t *, esp_now_rate_config_t *) { return ESP_OK; }
esp_err_t esp_now_register_send_cb(esp_now_send_cb_t cb) { g_send_cb = cb; return ESP_OK; }
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb) { g_recv_cb = cb; return ESP_OK; }

struct RadioEvent {
    int64_t              t_us;
    int                  kind;   /* 0 send callback (node), 1 deliver (display) */
    std::vector<uint8_t> data;
    const uint8_t       *src;
    bool                 ours;
    bool operator>(const RadioEvent &o) const { return t_us > o.t_us; }
};
static std::mutex g_radio_m;
static std::priority_queue<RadioEvent, std::vector<RadioEvent>, std::greater<RadioEvent>> g_radio_q;

/* Truth kept by the radio. */
static struct {
    uint64_t rng = 0x9E3779B97F4A7C15ull;
    int64_t  last_deliver_us = 0;
    int      burst_left = 0;
    bool     loss_on = false, outage = false, closed = false;
    uint32_t sent = 0, dropped = 0, delivered = 0;
    uint32_t run = 0, unrecoverable = 0;
    int64_t  last_delivery_host_us = 0;
    uint32_t gaps_ge_10ms = 0;
    std::vector<uint8_t> last_delivered;
} R;

static uint32_t rnd(uint32_t n)
{
    R.rng ^= R.rng << 13; R.rng ^= R.rng >> 7; R.rng ^= R.rng << 17;
    return (uint32_t)(R.rng % n);
}

esp_err_t esp_now_send(const uint8_t *, const uint8_t *data, size_t len)
{
    std::lock_guard<std::mutex> lk(g_radio_m);
    if (R.closed) return ESP_OK;                  /* end of run: counts frozen */
    int64_t t = qpc_us();
    R.sent++;
    g_radio_q.push(RadioEvent{t + 100, 0, {}, kNodeMac, true});
    bool drop = R.outage || (R.burst_left > 0) || (R.loss_on && rnd(100) == 0);
    if (R.burst_left > 0) R.burst_left--;
    if (drop) {
        R.dropped++;
        R.run++;
        return ESP_OK;
    }
    if (R.run > JR_NSAMP - 1) R.unrecoverable += R.run - (JR_NSAMP - 1);
    R.run = 0;
    int64_t at = t + 350 + rnd(151);
    if (at <= R.last_deliver_us) at = R.last_deliver_us + 20;   /* stays in order on air */
    R.last_deliver_us = at;
    g_radio_q.push(RadioEvent{at, 1, std::vector<uint8_t>(data, data + len), kNodeMac, true});
    return ESP_OK;
}

static void radio_inject(const std::vector<uint8_t> &d, const uint8_t *src, int64_t delay_us)
{
    std::lock_guard<std::mutex> lk(g_radio_m);
    g_radio_q.push(RadioEvent{qpc_us() + delay_us, 1, d, src, false});
}

static void radio_thread()
{
    SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
    wifi_pkt_rx_ctrl_t rxc = {};
    rxc.rssi = -45;
    for (;;) {
        RadioEvent ev;
        {
            std::lock_guard<std::mutex> lk(g_radio_m);
            if (g_radio_q.empty() || g_radio_q.top().t_us > qpc_us()) continue;
            ev = g_radio_q.top();
            g_radio_q.pop();
        }
        if (ev.kind == 0) {
            g_board = NODE;
            if (g_send_cb) g_send_cb(kNodeMac, ESP_NOW_SEND_SUCCESS);
        } else {
            if (ev.ours) {
                std::lock_guard<std::mutex> lk(g_radio_m);
                int64_t h = qpc_us();
                if (R.last_delivery_host_us && h - R.last_delivery_host_us >= JOINT_RX_OUTAGE_US)
                    R.gaps_ge_10ms++;
                R.last_delivery_host_us = h;
                R.delivered++;
                R.last_delivered = ev.data;
            }
            g_board = DISP;
            esp_now_recv_info_t info = {};
            uint8_t src[6];
            memcpy(src, ev.src, 6);
            info.src_addr = src;
            info.rx_ctrl = &rxc;
            if (g_recv_cb) g_recv_cb(&info, ev.data.data(), (int)ev.data.size());
        }
        g_board = HOST;
    }
}

/* ======================================================================
 *  UART to the simulated STM32: TCP to tools/esp_link_sim.py
 * ==================================================================== */
static SOCKET            g_sock = INVALID_SOCKET;
static std::mutex        g_tx_m, g_rx_m;
static std::deque<uint8_t> g_rx;
static int               g_uart_port = 5011;

void HardwareSerial::begin(unsigned long, uint32_t, int8_t, int8_t)
{
    WSADATA w;
    WSAStartup(MAKEWORD(2, 2), &w);
    for (int i = 0; i < 100 && g_sock == INVALID_SOCKET; i++) {
        SOCKET s = socket(AF_INET, SOCK_STREAM, IPPROTO_TCP);
        sockaddr_in a = {};
        a.sin_family = AF_INET;
        a.sin_port = htons((u_short)g_uart_port);
        inet_pton(AF_INET, "127.0.0.1", &a.sin_addr);
        if (connect(s, (sockaddr *)&a, sizeof(a)) == 0) {
            BOOL one = TRUE;
            setsockopt(s, IPPROTO_TCP, TCP_NODELAY, (const char *)&one, sizeof(one));
            g_sock = s;
        } else {
            closesocket(s);
            Sleep(100);
        }
    }
    if (g_sock == INVALID_SOCKET) {
        std::printf("host| cannot reach the simulated STM32 on port %d\n", g_uart_port);
        std::_Exit(4);
    }
    std::thread([] {
        char b[4096];
        for (;;) {
            int n = recv(g_sock, b, sizeof(b), 0);
            if (n <= 0) return;
            std::lock_guard<std::mutex> lk(g_rx_m);
            g_rx.insert(g_rx.end(), b, b + n);
        }
    }).detach();
}
size_t HardwareSerial::write(const uint8_t *buf, size_t n)
{
    std::lock_guard<std::mutex> lk(g_tx_m);   /* the core's UART mutex */
    size_t done = 0;
    while (done < n) {
        int k = send(g_sock, (const char *)buf + done, (int)(n - done), 0);
        if (k <= 0) return done;
        done += (size_t)k;
    }
    return n;
}
int HardwareSerial::available() { std::lock_guard<std::mutex> lk(g_rx_m); return (int)g_rx.size(); }
int HardwareSerial::read()
{
    std::lock_guard<std::mutex> lk(g_rx_m);
    if (g_rx.empty()) return -1;
    int b = g_rx.front();
    g_rx.pop_front();
    return b;
}

/* ======================================================================
 *  Scenario
 * ==================================================================== */
void node_setup();
void node_loop();

static std::atomic<bool> g_disp_stop{false}, g_disp_done{false};
static uint32_t g_bad_total = 0, g_telem_frames_seen = 0;
static JointRxView g_final;

static void display_board()
{
    g_board = DISP;
    UartLink_Begin(16, 15);
    JointRx_Begin();
    uint32_t next_ui = millis(), next_log = millis() + 1000;
    bool cmds_sent = false;
    uint32_t last_tseq = 0;
    JointRxView v;
    while (!g_disp_stop) {
        UartLink_Poll();
        uint32_t now = millis();
        if ((int32_t)(now - next_ui) >= 0) {
            next_ui += 33;
            JointRx_GetView(&v);
            const EspTelemetry_t *t = UartLink_LastTelemetry();
            if (t && t->seq != last_tseq) { last_tseq = t->seq; g_telem_frames_seen++; }
        }
        if (!cmds_sent && since_start_s() > 3.0) {
            cmds_sent = true;                  /* UI commands interleave with forwards */
            for (int i = 0; i < 10; i++) UartLink_SendMode(CTRL_MODE_IDLE);
        }
        if ((int32_t)(now - next_log) >= 0) {
            next_log += 1000;
            JointRx_EverySecond();
            JointRx_GetView(&v);
            g_bad_total += v.win_bad;
        }
        Sleep(1);
    }
    JointRx_EverySecond();
    JointRx_GetView(&g_final);
    g_bad_total += g_final.win_bad;
    g_disp_done = true;
}

static int g_fails = 0;
static void check(const char *what, long long expect, long long got)
{
    bool ok = expect == got;
    if (!ok) g_fails++;
    std::printf("host| CHECK %-44s expected %8lld  got %8lld  %s\n", what, expect, got, ok ? "PASS" : "FAIL");
}

int main(int argc, char **argv)
{
    double run_s = 20.0;
    const char *report = nullptr;
    for (int i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "--seconds") && i + 1 < argc) run_s = atof(argv[++i]);
        else if (!strcmp(argv[i], "--port") && i + 1 < argc) g_uart_port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--report") && i + 1 < argc) report = argv[++i];
    }
    timeBeginPeriod(1);
    g_start_host_us = qpc_us();
    for (int b = 0; b < 3; b++) g_t0_us[b] = board_us(b);
    g_sensor[0].joint = 0; g_sensor[0].cs = 3;
    g_sensor[1].joint = 1; g_sensor[1].cs = 4;
    for (auto &s : g_sensor) s.settled_at_us = qpc_us() + 2000;
    for (int i = 0; i < 64; i++) g_pin[i] = HIGH;

    std::printf("host| joint link simulation, %.0f s, simulated STM32 on port %d\n", run_s, g_uart_port);
    std::thread(radio_thread).detach();
    std::thread disp(display_board);
    Sleep(300);                                   /* display up before the node */
    std::thread([] { g_board = NODE; node_setup(); for (;;) node_loop(); }).detach();

    struct Step { double at; std::function<void()> fn; const char *what; };
    std::vector<uint8_t> foreign(sizeof(JrPacket_t), 0);
    Step steps[] = {
        {1.0,  [] { std::lock_guard<std::mutex> lk(g_radio_m); R.loss_on = true; }, "1 % random loss on"},
        {5.0,  [] { std::lock_guard<std::mutex> lk(g_radio_m); R.burst_left = 2; }, "lose 2 packets in a row (recoverable)"},
        {7.0,  [] { std::lock_guard<std::mutex> lk(g_radio_m); R.burst_left = 4; }, "lose 4 packets in a row (2 samples gone)"},
        {9.0,  [] { std::lock_guard<std::mutex> lk(g_radio_m); R.outage = true; }, "radio outage starts"},
        {9.025,[] { std::lock_guard<std::mutex> lk(g_radio_m); R.outage = false; }, "radio outage ends (25 ms)"},
        {11.0, [] { g_sensor[0].weak = true; }, "joint 2 magnet weak (MAGL)"},
        {11.5, [] { g_sensor[0].weak = false; }, "joint 2 magnet back"},
        {13.0, [] { g_sensor[1].present = false; }, "joint 3 sensor unplugged"},
        {13.3, [] { g_sensor[1].present = true; }, "joint 3 sensor back"},
        {14.0, [] { g_sensor[0].flip_next_angle = true; }, "one flipped bit on a joint 2 reply"},
        {15.0, [&] {
             for (int k = 0; k < 200; k++) {    /* another node, 1 kHz for 200 ms */
                 JrPacket_t p = {};
                 p.magic = JR_MAGIC; p.version = JR_VERSION; p.seq = 500000 + k;
                 std::vector<uint8_t> d((uint8_t *)&p, (uint8_t *)&p + sizeof(p));
                 radio_inject(d, kForeignMac, 1000 * k);
             }
         }, "foreign node talks for 200 ms"},
        {16.0, [] {
             JrPacket_t p = {}; p.magic = JR_MAGIC; p.version = 9;
             radio_inject(std::vector<uint8_t>((uint8_t *)&p, (uint8_t *)&p + sizeof(p)), kNodeMac, 0);
         }, "malformed packet (version 9)"},
        {17.0, [] {
             std::vector<uint8_t> d;
             { std::lock_guard<std::mutex> lk(g_radio_m); d = R.last_delivered; }
             radio_inject(d, kNodeMac, 0);
         }, "duplicate of the last packet"},
        {run_s - 0.6, [] { std::lock_guard<std::mutex> lk(g_radio_m); R.loss_on = false; }, "random loss off"},
    };
    for (auto &s : steps) {
        if (s.at >= run_s) continue;
        while (since_start_s() < s.at) Sleep(1);
        s.fn();
        std::printf("host| t=%6.3f s  %s\n", since_start_s(), s.what);
    }
    while (since_start_s() < run_s) Sleep(5);
    { std::lock_guard<std::mutex> lk(g_radio_m); R.closed = true; }
    Sleep(50);                                    /* packets in flight land */
    g_disp_stop = true;
    while (!g_disp_done) Sleep(5);

    uint32_t sent, dropped, delivered, unrec, gaps;
    {
        std::lock_guard<std::mutex> lk(g_radio_m);
        sent = R.sent; dropped = R.dropped; delivered = R.delivered;
        unrec = R.unrecoverable; gaps = R.gaps_ge_10ms;
    }
    std::printf("host| radio truth: node sent %u, dropped %u, delivered %u\n", sent, dropped, delivered);
    const JointRxView &v = g_final;
    check("display: packets accepted = delivered", delivered, v.tot_rx);
    check("display: packets lost = dropped", dropped, v.tot_lost);
    check("display: samples lost after repeats", unrec, v.tot_lost_samples);
    check("display: outages (gaps >= 10 ms)", gaps, v.tot_outages);
    check("display: node changes (foreign node ignored)", 0, v.node_changes);
    check("display: foreign packets counted", 200, v.tot_foreign);
    check("display: malformed packets counted", 1, g_bad_total);
    check("display: forward queue drops", 0, v.fwd_drops);
    check("display: joint 2 parity flip injected", 1, g_sensor[0].flips.load());
    std::printf("host| display: STM32 telemetry frames seen %u, UART CRC errors %u\n",
                g_telem_frames_seen, UartLink_CrcErrors());
    check("display: STM32 telemetry arriving", 1, g_telem_frames_seen > (uint32_t)(run_s * 20) ? 1 : 0);
    check("display: UART CRC errors", 0, UartLink_CrcErrors());

    if (report) {
        FILE *f = fopen(report, "w");
        if (f) {
            fprintf(f, "{\"tot_rx\": %u, \"tot_lost\": %u, \"tot_lost_samples\": %u, \"tot_outages\": %u}\n",
                    v.tot_rx, v.tot_lost, v.tot_lost_samples, v.tot_outages);
            fclose(f);
        }
    }
    std::printf("host| RESULT %s (%d failed)\n", g_fails ? "FAIL" : "PASS", g_fails);
    std::fflush(stdout);
    closesocket(g_sock);
    std::_Exit(g_fails ? 1 : 0);
}
