/* Host stand-in for ESP-NOW (ESP-IDF 5.3 signatures). The simulated radio in
 * sim_platform.cpp carries packets from the node to the display. */
#pragma once
#include "esp_wifi.h"

typedef enum { ESP_NOW_SEND_SUCCESS = 0, ESP_NOW_SEND_FAIL } esp_now_send_status_t;

typedef struct {
    uint8_t          peer_addr[6];
    uint8_t          lmk[16];
    uint8_t          channel;
    wifi_interface_t ifidx;
    bool             encrypt;
    void            *priv;
} esp_now_peer_info_t;

typedef struct {
    wifi_phy_mode_t phymode;
    wifi_phy_rate_t rate;
    bool            ersu;
    bool            dcm;
} esp_now_rate_config_t;

typedef struct esp_now_recv_info {
    uint8_t            *src_addr;
    uint8_t            *des_addr;
    wifi_pkt_rx_ctrl_t *rx_ctrl;
} esp_now_recv_info_t;

typedef void (*esp_now_recv_cb_t)(const esp_now_recv_info_t *info, const uint8_t *data, int len);
typedef void (*esp_now_send_cb_t)(const uint8_t *mac_addr, esp_now_send_status_t status);

esp_err_t esp_now_init(void);
esp_err_t esp_now_add_peer(const esp_now_peer_info_t *peer);
esp_err_t esp_now_set_peer_rate_config(const uint8_t *peer_addr, esp_now_rate_config_t *config);
esp_err_t esp_now_register_send_cb(esp_now_send_cb_t cb);
esp_err_t esp_now_register_recv_cb(esp_now_recv_cb_t cb);
esp_err_t esp_now_send(const uint8_t *peer_addr, const uint8_t *data, size_t len);
