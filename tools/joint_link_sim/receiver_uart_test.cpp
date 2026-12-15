/* receiver_uart_test.cpp: PC test of the base receiver's own UART framing
 * (ESP32C3_CartReceiver/src/uart_link.cpp, built unchanged) into the M4's
 * USART6 parser (CM4/Core/Src/joint_uart_rx.c) and joint handler
 * (joint_link.c). Built by run.sh.
 *
 * HardwareSerial is replaced by a byte capture. Each captured frame goes into
 * a 512-byte DMA ring at 2 Mbaud (5 us per byte), wrapping several times, with
 * an idle event after each frame and a transfer-complete event at each wrap,
 * as on the chip. The node takes sample k at T0 + 1000k us and sends 40 us
 * later; the frame ends 300 (radio, = JOINT_RADIO_LATENCY_US) + 100 (forward,
 * fwd_us) + 215 (UART) us after that, so every published sample time must come
 * back as exactly T0 + 1000k. */
#include <stdio.h>
#include <string.h>
#include <vector>
#include "HardwareSerial.h"
#include "uart_link.h"
extern "C" {
#include "shared_state.h"
#include "joint_link.h"
#include "joint_uart_rx.h"
SharedState_t g_shared;
}

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { g_fail++; printf("FAIL line %d: ", __LINE__); \
                              printf(__VA_ARGS__); printf("\n"); } } while (0)

/* HardwareSerial stand-in: records begin() and captures write(). */
static unsigned long g_baud = 0;
static uint32_t g_config = 0;
static int g_rx_pin = 99, g_tx_pin = 99;
static std::vector<uint8_t> g_tx;
void HardwareSerial::begin(unsigned long baud, uint32_t config, int8_t rx_pin, int8_t tx_pin)
{
    g_baud = baud; g_config = config; g_rx_pin = rx_pin; g_tx_pin = tx_pin;
}
size_t HardwareSerial::write(const uint8_t *buf, size_t n) { g_tx.insert(g_tx.end(), buf, buf + n); return n; }
int HardwareSerial::available() { return 0; }
int HardwareSerial::read() { return -1; }

#define RING    512u
#define BYTE_US 5u
#define T0      1000000u
static uint8_t  ring[RING];
static uint16_t head = 0, tail = 0;

static void ring_put(const uint8_t *b, size_t n, uint32_t *t)
{
    for (size_t i = 0; i < n; i++) {
        ring[head] = b[i];
        *t += BYTE_US;                                  /* this byte ends now */
        head = (uint16_t)((head + 1u) % RING);
        if (head == 0)                                  /* DMA transfer complete */
            JointUartRx_Drain(ring, RING, &tail, head, *t, BYTE_US * 1000u, JOINT_FRAME_US(JR_CART_UART_BAUD));
    }
}

int main()
{
    memset(&g_shared, 0, sizeof(g_shared));
    JointLink_Reset();
    JointUartRx_Reset();

    UartLink_Begin(21);                                 /* main.cpp: kPinTx = 21 (D6) */
    CHECK(g_baud == JR_CART_UART_BAUD && g_baud == 2000000u, "baud %lu", g_baud);
    CHECK(g_config == SERIAL_8N1, "8N1");
    CHECK(g_rx_pin == -1 && g_tx_pin == 21, "pins rx %d tx %d", g_rx_pin, g_tx_pin);

    const uint32_t first = 500, n = 40;
    for (uint32_t k = first; k < first + n; k++) {
        JrForward_t f;
        memset(&f, 0, sizeof(f));
        f.pkt.magic = JR_MAGIC; f.pkt.version = JR_VERSION; f.pkt.seq = k;
        for (uint32_t i = 0; i < JR_NSAMP; i++) {
            f.pkt.s[i].age_us = (uint16_t)(1000u * i + 40u);
            f.pkt.s[i].raw[0] = (uint16_t)(k - i);
            f.pkt.s[i].raw[1] = (uint16_t)(0x3FFFu - (k - i));
        }
        f.fwd_us = 100; f.rssi_dbm = -45;

        g_tx.clear();
        CHECK(UartLink_SendJoints(&f) == 0, "send %u", (unsigned)k);
        CHECK(g_tx.size() == ESPLINK_OVERHEAD + sizeof(JrForward_t), "frame %u is %u bytes, one write",
              (unsigned)k, (unsigned)g_tx.size());
        if (k == first) {
            printf("frame: %u bytes, header %02X %02X %02X %02X, %.0f us at %u baud\n", (unsigned)g_tx.size(),
                   g_tx[0], g_tx[1], g_tx[2], g_tx[3], g_tx.size() * 10e6 / JR_CART_UART_BAUD,
                   (unsigned)JR_CART_UART_BAUD);
            CHECK(g_tx[0] == ESPLINK_SYNC0 && g_tx[1] == ESPLINK_SYNC1 && g_tx[2] == ESPLINK_TYPE_JOINTS &&
                  g_tx[3] == sizeof(JrForward_t), "header");
        }
        uint32_t end = T0 + 1000u * k + 40u + 300u + 100u + JOINT_FRAME_US(JR_CART_UART_BAUD);
        uint32_t t   = end - (uint32_t)g_tx.size() * BYTE_US;   /* start of the burst */
        ring_put(g_tx.data(), g_tx.size(), &t);
        JointUartRx_Drain(ring, RING, &tail, head, t, BYTE_US * 1000u, JOINT_FRAME_US(JR_CART_UART_BAUD));
    }

    const joint_uart_stats_t *st = JointUartRx_Stats();
    printf("parser: %u joint frames, %u bad CRC, %u length errors, %u other frames\n",
           (unsigned)st->frames, (unsigned)st->crc_err, (unsigned)st->len_err, (unsigned)st->other);
    printf("joint_link: %u samples published, %u lost, RSSI %d dBm\n",
           (unsigned)g_shared.joint_head, (unsigned)g_shared.joint_lost, (int)g_shared.joint_rssi);
    CHECK(st->frames == n && st->crc_err == 0 && st->len_err == 0 && st->other == 0, "parser counts");
    CHECK(g_shared.joint_head == n, "%u samples published, want %u", (unsigned)g_shared.joint_head, (unsigned)n);
    CHECK(g_shared.joint_lost == 0, "none lost");
    CHECK(g_shared.joint_rssi == -45, "RSSI carried through");

    int exact = 0;
    for (uint32_t j = 0; j < JOINT_RING_LEN; j++) {
        uint32_t e = (g_shared.joint_head - JOINT_RING_LEN + j) % JOINT_RING_LEN;
        uint32_t idx = g_shared.joint_ring[e].idx, want = T0 + 1000u * idx;
        CHECK(idx == first + n - JOINT_RING_LEN + j, "order: %u", (unsigned)idx);
        CHECK(g_shared.joint_ring[e].t_us == want, "sample %u time %u, want %u", (unsigned)idx,
              (unsigned)g_shared.joint_ring[e].t_us, (unsigned)want);
        CHECK(g_shared.joint_ring[e].raw[0] == (uint16_t)idx &&
              g_shared.joint_ring[e].raw[1] == (uint16_t)(0x3FFFu - idx), "sample %u raw values", (unsigned)idx);
        exact += g_shared.joint_ring[e].t_us == want;
    }
    printf("last %u samples: %d exact to the microsecond, raw values intact\n", (unsigned)JOINT_RING_LEN, exact);
    printf("receiver_uart_test: %s (%d failed)\n", g_fail ? "FAIL" : "PASS", g_fail);
    return g_fail ? 1 : 0;
}
