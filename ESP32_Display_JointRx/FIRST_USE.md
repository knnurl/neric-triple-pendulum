# ESP32-S3-Touch-LCD-4.3 — First Use & Programming Guide

Board-specific bring-up notes for the **Waveshare ESP32-S3-Touch-LCD-4.3**
(the pendulum demo console). Distilled from the
[Waveshare wiki](https://www.waveshare.com/wiki/ESP32-S3-Touch-LCD-4.3).

---

## Status (2026-12-12)

The two problems this guide was written around are now fixed in the
PlatformIO firmware, in both `ESP32_Display` and `ESP32_Display_JointRx`:

1. **Backlight, LCD reset and touch reset are CH422G expander outputs, not
   GPIOs.** `display_drv.cpp` now drives them: EXIO1 TP_RST, EXIO2 DISP,
   EXIO3 LCD_RST, EXIO4 SD_CS, EXIO5 USB_SEL. Before, the CH422G was never
   set up, so the screen would have stayed black. The RGB pin map is also
   corrected from the schematic: R1 is GPIO2, not GPIO9.
2. **Core 3.x.** `platformio.ini` now pins pioarduino 53.03.13 (Arduino-ESP32
   3.1.3).

Both projects build. **Neither has run on the board yet.** If the screen
stays dark, use the Arduino IDE route below (Steps 2 to 5) to prove the
hardware with Waveshare's demo first.

---

## Board facts (confirmed from the wiki)

| Item | Value |
|---|---|
| Module | ESP32-S3-**N16R8** → 16 MB flash, **8 MB OPI PSRAM** |
| Panel | 800×480 RGB, controllerless (driven by `ESP32_Display_Panel` lib) |
| Touch | GT911, I²C address **0x5D** |
| I/O expander | **CH422G** — drives LCD_BL, LCD_RST, TP_RST, SD_CS (EXIO4), USB_SEL |
| Flashing | via the Type-C port silk-screened **"UART"** (onboard CH343 auto-download) |
| Recommended Arduino core | Arduino-ESP32 **v3.0.7** |
| I²C addresses in use | 0x5D (GT911) + 0x20–0x27 / 0x30–0x3f (CH422G) — don't reuse |

---

## Step 1 — First power-on (no programming yet)

Plug USB-C into the port labelled **UART** on the silkscreen. The board ships
with a factory demo — the screen should light and show a UI. If it does, the
panel + backlight + CH422G are all healthy. (Optional: reflash the provided
test firmware from the Demo zip's `\Firmware` folder to re-confirm.)

---

## Step 2 — Toolchain (Arduino IDE)

1. Install **Arduino IDE 2.x**. **Critical:** the install / sketchbook path
   must contain **no spaces or non-English characters** — the FAQ lists this
   as the #1 cause of "missing lv_conf.h".
2. Boards Manager → install **esp32 by Espressif Systems v3.0.7**.
3. Download **ESP32-S3-Touch-LCD-4.3-Demo.zip** from the wiki Resources section.
4. Install these libraries **offline, from the demo zip** (so versions match):
   - **ESP32_Display_Panel** (≥ 0.1.4)
   - **ESP32_IO_Expander** (≥ 0.0.4)
   - **lvgl 8.4.0**
   - the demo's **lv_conf.h**

---

## Step 3 — Tools-menu settings (the #1 black-screen cause — match exactly)

```
Board:            ESP32S3 Dev Module   (or "Waveshare ESP32-S3-Touch-LCD-4.3" if listed)
Flash Size:       16MB (128Mb)
PSRAM:            OPI PSRAM            <- must be OPI, not "Disabled"
Flash Mode:       QIO 80MHz
Partition Scheme: Huge APP (3MB)  or  16M Flash (3MB APP/9.9MB FATFS)  <- our UI needs the room
USB CDC On Boot:  Enabled
Upload Mode:      UART0 / Hardware CDC
Upload Speed:     921600
Port:             the CH343 COM port (Device Manager -> Ports)
```

---

## Step 4 — Flash `09_lvgl_Porting`, confirm screen **and** touch

- In `ESP_Panel_Board_Custom.h` enable touch: `#define ESP_OPEN_TOUCH 1`.
- Upload. **If the COM port isn't recognised:** hold **BOOT**, plug in USB,
  release BOOT (download mode). After upload, press **RESET** to run.
- You should see their LVGL widgets demo with working touch.
- **Stop here until this works** — everything below depends on it.

---

## Step 5 — Graft our UI onto the working demo

Our files need nothing but a live LVGL. Copy into the demo sketch folder:
**`ui.cpp`, `ui.h`, `uart_link.cpp`, `uart_link.h`, `esp_link_proto.h`**.
Then in the demo's `setup()` / `app_main`, replace their example-UI call with
ours (keep their init + LVGL mutex):

```cpp
#include "ui.h"
#include "uart_link.h"

// ... after their IO-expander + panel + touch + lvgl init ...
UartLink_Begin(UART_RX_PIN, UART_TX_PIN);   // RX 6, TX 43: see Step 6
lvgl_port_lock(-1);                          // their mutex helper
Ui_Init();
lvgl_port_unlock();

// in loop() (or a timer):
UartLink_Poll();
Ui_UpdateTelemetry(UartLink_LastTelemetry(), millis());
```

Note: the demo uses LVGL **8.4**; our UI is written against the 8.3 API, which
is source-compatible within the 8.x line. If any widget call differs, it will
be a trivial signature fix.

---

## Step 6 — Link to the STM32: no UART header, one soldered wire

Checked against the schematic (ESP32-S3-LCD-4.3) on 2026-12-12. This replaces
the earlier advice to use a "UART PH2.0 header", which doesn't exist:

- **No UART header.** The PH2.0 headers are Sensor AD (GPIO6), I2C (GPIO8/9
  through a level shifter), CAN (TJA1051) and RS485 (SP3485).
- **`05_UART_Test` uses the "UART" USB-C port.** That's the CH343 chip on
  GPIO43 (through R97, 499 ohm) and GPIO44, which the CH343 drives.
- **GPIO15/16 are the RS485 port.** It has automatic direction switching,
  so only half-duplex A/B comes out.

The firmware uses **TX = GPIO43**, tapped with a wire on R97's CH343-side pad
to PD6, and **RX = GPIO6** on Sensor AD pin 3, fed from PD5 through 1 k. The
full table and notes are in README.md, "Wiring to STM32".

---

## Gotchas worth pre-empting (from the wiki FAQ)

- **No screen after a successful flash** → wrong Tools settings; re-check Flash
  16MB + **PSRAM OPI**, then press RESET.
- **`esp_memory_utils.h: No such file`** → esp32 core < 3.0.2; use 3.0.7.
- **`missing lv_conf.h`** → a non-English / spaced path in the library location.
- **COM port not found** → BOOT-hold download mode (Step 4).
- **RGB "drift" / torn image** → known RGB-LCD effect; see the ESP RGB-LCD FAQ
  (bounce-buffer / PSRAM bandwidth). The `ESP32_Display_Panel` defaults handle
  it; leave PCLK at the demo's value (~21 MHz) unless you have reason to change.
- **First compile is very slow** → normal.

---

## Frame-rate config (if you later tune performance, ESP-IDF path)

The wiki's menuconfig recommendations for the LVGL benchmark (single core
~26 FPS @ PCLK 21 MHz):

```
CONFIG_FREERTOS_HZ=1000
CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ_240=y
CONFIG_ESPTOOLPY_FLASHMODE_QIO=y
CONFIG_ESPTOOLPY_FLASHFREQ_120M=y        # consistent with PSRAM
CONFIG_SPIRAM_MODE_OCT=y
CONFIG_SPIRAM_SPEED_120M=y               # + CONFIG_IDF_EXPERIMENTAL_FEATURES=y
CONFIG_SPIRAM_FETCH_INSTRUCTIONS=y
CONFIG_SPIRAM_RODATA=y
CONFIG_ESP32S3_DATA_CACHE_LINE_64B=y
CONFIG_COMPILER_OPTIMIZATION_PERF=y
# LVGL 8.3:
#   LV_MEM_CUSTOM 1, LV_MEMCPY_MEMSET_STD 1, LV_ATTRIBUTE_FAST_MEM IRAM_ATTR
```

---

## Reference links

- Wiki: https://www.waveshare.com/wiki/ESP32-S3-Touch-LCD-4.3
- Demo zip: on the wiki, Resources → Demo
- Schematic: https://files.waveshare.com/wiki/ESP32-S3-Touch-LCD-4.3/manual/ESP32-S3-Touch-LCD-4.3-Sch.pdf
- CH422G datasheet: https://files.waveshare.com/wiki/common/CH422DS1_EN.pdf
- GT911 datasheet: https://files.waveshare.com/wiki/common/GT911_EN_Datasheet.pdf
- LVGL 8.x docs: https://docs.lvgl.io/8.3/
- ESP RGB-LCD driver: https://docs.espressif.com/projects/esp-idf/en/release-v5.3/esp32s3/api-reference/peripherals/lcd/rgb_lcd.html
- GT911 driver (esp-bsp): https://github.com/espressif/esp-bsp/tree/master/components/lcd_touch/esp_lcd_touch_gt911
