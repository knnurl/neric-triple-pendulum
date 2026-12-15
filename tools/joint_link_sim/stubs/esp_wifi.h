/* Host stand-in: only the esp_wifi names the joint-link firmware uses. */
#pragma once
#include "Arduino.h"

typedef enum { WIFI_SECOND_CHAN_NONE = 0 } wifi_second_chan_t;
typedef enum { WIFI_IF_STA = 0 } wifi_interface_t;
typedef enum { WIFI_PHY_MODE_11G = 2 } wifi_phy_mode_t;
typedef enum { WIFI_PHY_RATE_6M = 0x0B, WIFI_PHY_RATE_24M = 0x09 } wifi_phy_rate_t;

typedef struct {
    signed rssi : 8;
} wifi_pkt_rx_ctrl_t;

esp_err_t esp_wifi_set_channel(uint8_t primary, wifi_second_chan_t second);
