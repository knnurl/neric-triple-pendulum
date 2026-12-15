# ESP32-S3 Pendulum Console, with the joints 2 + 3 receiver

A copy of [../ESP32_Display](../ESP32_Display) that also receives joints 2 and 3
over ESP-NOW from the link 2 node ([../ESP32C3_JointNode](../ESP32C3_JointNode)).
Everything below the next heading is the original console README and still
applies.

## What this copy adds

| File | What |
|---|---|
| `include/joint_radio_proto.h` | Packet format. Byte-identical to the node's copy. |
| `src/joint_rx.cpp`, `.h` | ESP-NOW receiver and link statistics. Byte-identical in `ESP32C3_CartReceiver`, which builds it with forwarding on. |
| `src/ui.cpp` | EXPERT page: "JOINTS 2 + 3 RADIO" block with both angles and the link state. It works without the STM32. |
| `src/main.cpp` | Starts the receiver after the display; one `jr ...` log line a second on USB serial |
| `src/uart_link.cpp` | `UartLink_SendJoints()`: frame type `ESPLINK_TYPE_JOINTS` (0x30) |

The display bring-up and build fixes of 2026-12-12 are in both copies (see
"Display bring-up" below): the schematic's pin map, the CH422G, the GT911
reset, float labels, core 3.1.3, the vendored GT911 driver, and the
`<sys/cdefs.h>` include ahead of `esp_link_proto.h`.

The build has been checked: `pio run` succeeds here (RAM 14 %, flash 41 %).
It hasn't run on the board.

The receiver logic and the UART forwarding have also been checked against a
simulated node, radio and STM32: `tools/joint_link_sim/run.sh`.

- **Start-up order.** `JointRx_Begin()` runs before `Display_Init()`. Wi-Fi
  start-up writes to flash, which makes the PSRAM frame buffer unreachable;
  with the screen already running, its bounce-buffer interrupt panicked and
  the board rebooted every 1.26 s (found on the board, 2026-12-15).
- **Cores.** The radio's receive callback runs in the Wi-Fi task on core 0.
  LVGL and `loop()` run on core 1 and only read snapshots, so a slow redraw
  can't delay a packet.
- **Node lock.** Only the node in `JOINT_NODE_MAC` (`src/joint_rx.h`, set to
  the link 2 node, 3C:DC:75:3B:82:18) is accepted. Packets from any other node
  are counted as foreign. Set it to all zeros to take the first node heard
  instead; the receiver then switches only after that node has been silent
  for 1 s.
- **Forwarding to the STM32 is off** (`JOINT_FORWARD_TO_STM32 0` in
  `src/joint_rx.h`). The base receiver
  ([../ESP32C3_CartReceiver](../ESP32C3_CartReceiver)) carries the joints to
  the STM32 on its own UART (USART6, 2 Mbaud). The display only shows them,
  and its console link stays free.
  - **Without the base receiver** you can set the switch to 1 here. The joints
    then share the console UART at 921 600.
  - **Needs M4 firmware with the 0x30 handler**
    (`CM4/Core/Src/joint_link.c`, 2026-12-12 on). It publishes every
    sample, with its own time on the shared TIM5 clock, to
    `g_shared.joint_ring[]` for the M7, and sends no ACK.
  - **Older M4 firmware** answers each 0x30 with a `BAD_TYPE` ACK. Simulated
    at 1 kHz (`tools/joint_link_sim/run.sh current`), that kept its TX line
    15 % busy, dropped 8 to 15 % of its telemetry frames (two runs), and buried the real
    command ACKs under about 900 `BAD_TYPE` ACKs a second. Set the switch
    to 0 for such firmware.
  - **Bandwidth:** each frame is 43 bytes, 467 us at 921 600 baud, so the
    display-to-STM32 direction runs about half full.
  - **Sample time on the M4:** frame end − 467 us (UART) − `fwd_us` − radio
    latency − `age_us`. The radio latency is `JOINT_RADIO_LATENCY_US` in
    `CM4/Core/Inc/joint_link.h`: 300 us, an estimate that still needs
    measuring.
- **STM32 link:** one soldered wire plus the Sensor AD header (see "Wiring
  to STM32" below).
- **Radio and RGB panel together** are a known ESP32-S3 risk: Wi-Fi traffic
  can make an RGB panel drift or tear. If the picture tears when the node is
  on, that's the cause. The fixes are bounce buffers or a lower PCLK (see
  FIRST_USE.md). [Verify on the board]

---

# ESP32-S3 Pendulum Console (original README)

Companion firmware for the H755 pendulum project. Runs on a Waveshare
**ESP32-S3-Touch-LCD-4.3** (800×480 RGB display, GT911 touch). It is the
public-facing **demo console**: a professional dark-theme touch UI plus a
physical fader for the "try to balance it yourself" crowd demo.

## The UI

A persistent status bar (active mode pill, link + rail status) sits above
three pages, switched by a bottom nav bar:

- **LIVE** — a real-time cart + pendulum visualisation (the cart slides along
  a rail, the pole swings at the live measured angle) beside four KPI tiles
  (tilt from upright, cart position, cart velocity, loop health).
- **CHALLENGE** — the crowd demo. A large stopwatch scores how long the pole
  is kept within 30° of upright, with a best-time readout, a live tilt needle,
  and a second pendulum visualisation. Buttons: **TAKE OVER** (hand control to
  the fader), **LET COMPUTER** (hand control to the LQR — it holds the pole
  effortlessly, which is the whole point), and **STOP**. A veil blocks the page
  until the rail is homed.
- **EXPERT** — every mode (Idle / Manual-Pos / Manual-Vel / Swing-up / Balance
  / E-Stop), a setpoint slider, live LQR gain nudging (pick K0–K5, ±0.05), and
  Home / Zero-θ / Clear-Errors, plus decoded fault flags and loop stats.

All screens are styled explicitly in [src/ui.cpp](src/ui.cpp), so the look is
stable across LVGL point releases. Fonts and the LINE/ARC widgets it needs are
enabled in [include/lv_conf.h](include/lv_conf.h).

## Wiring to STM32

This board has no free UART header (Waveshare ESP32-S3-Touch-LCD-4.3,
WAV-25948; schematic checked 2026-12-12). GPIO15/16 drive the RS485 port and
GPIO43/44 go to the CH343 USB-serial chip. So the link uses the ESP32's own
TX pin, tapped with **one soldered wire**, and the one free GPIO on a
connector for RX:

| Display | | STM32 (Nucleo) |
|---|---|---|
| **TX = GPIO43**: wire soldered to **R97** (499 ohm), on the pad that goes to the CH343 | → | **PD6** (USART2_RX) |
| **RX = GPIO6**: Sensor AD header **J6 pin 3** ("AD") | ← **1 k** in series ← | **PD5** (USART2_TX) |
| GND: **J6 pin 2** | | GND |

Leave J6 pin 1 (3V3) unconnected. 921 600 baud, 8-N-1, 3.3 V on both sides,
no level shifter.

- **Finding R97:** it sits between the module's TXD0 pin (pin 37) and
  CH343P pin 5. A meter shows which pad is which. Either pad would work
  electrically, because the STM32 only listens on it. On the CH343 side, R97
  stays in series and protects GPIO43.
- **Why it's safe:** the soldered wire only feeds an STM32 input, so nothing
  ever drives against GPIO43. Flashing and logging through the "UART" USB-C
  port still work with the STM32 attached. A PC on that port also sees the
  display's TX traffic, which is harmless.
- **The 1 k resistor** on PD5 to GPIO6 stops the STM32 powering the display
  through GPIO6's protection diode while the display is off. At 921 600 baud
  it costs nothing.
- **Boot text:** at every reset the ESP32's ROM prints its boot text on
  GPIO43 at 115 200 baud, which the STM32 sees as framing errors. The M4
  restarts its DMA reception after any UART error (`EspLink_OnRxErrorISR`,
  added 2026-12-12). Before that fix, one error left it deaf until reset.
- **Ground loop:** this link joins the two grounds. Don't also plug the
  display into the PC while the motor is armed: the same rule as the ST-Link.

**Do not** use GPIO 17/18: those are LCD blue-data pins on this board.

## The physical fader (manual-balance demo)

**Recommended wiring: the fader is a slide potentiometer wired to the STM32's
existing pot input (PA3 / ADC1), _not_ to the ESP32.** Rationale:

- It is electrically identical to the rotary pot [`pot_ctrl.c`](../CM7/Core/Src/pot_ctrl.c)
  already reads — wiper to PA3, ends to 3V3/GND. **Zero new firmware:**
  `pot_ctrl.c` already maps it to an absolute rail position through the
  `rail_limits` soft/hard limits, so the fader inherits the entire safety
  envelope for free.
- **Lowest latency** — the fader sits inside the 5 kHz M7 loop, not behind the
  50 Hz UART link. Manual balancing is hard enough without added lag.

With that wiring the **ESP32 does not read the fader at all** — it shows the
resulting cart/pole motion and scores the challenge. The `CHALLENGE` page's
**TAKE OVER** button just sends `POT_POSITION`; the person then slides the
fader and the cart follows (fader-left → cart-left, the intuitive "get under
the falling pole" mapping). **LET COMPUTER** sends `BALANCE`.

> Demo flow: Home the rail → hold the pole up and press **Zero θ** → **TAKE
> OVER** and let a visitor try (centre the fader first so the position-match
> gate arms) → when they give up, **LET COMPUTER** and watch the LQR hold it.

*Alternative (not recommended): read the fader on a spare ESP32 ADC pin and
send `SET_SETPOINT` frames.* This keeps all demo hardware on the console but
adds link latency to the manual path. If you go this way, add an ADC read in
`main.cpp` and call `UartLink_SendSetpoint()`; the UI is unchanged. To make the
manual feel like a velocity joystick instead of position tracking, send
`POT_VELOCITY` on TAKE OVER — a one-line change in `on_action()`.

## Build (PlatformIO)

```
cd ESP32_Display_JointRx
pio run
pio run -t upload
pio device monitor -b 115200
```

First build installs LVGL 8.4. Espressif's GT911 touch driver is vendored in
`lib/` (copied from the Waveshare ESP-IDF demo, Apache-2.0).

## Files

```
ESP32_Display_JointRx/
├── platformio.ini       # build config + library deps
├── include/
│   ├── esp_link_proto.h # MUST stay byte-identical to STM32's Common/Inc/esp_link_proto.h
│   └── lv_conf.h        # LVGL config
└── src/
    ├── main.cpp         # boot, LVGL tick, calls into display_drv + UI
    ├── display_drv.cpp  # esp_lcd_panel_rgb + esp_lcd_touch_gt911 glue
    ├── display_drv.h    # LCD/touch/CH422G pin map (from the board schematic)
    ├── uart_link.cpp    # UART parser + TX helpers (mirror of M4's esp_link.c)
    ├── uart_link.h
    ├── ui.cpp           # professional 3-page LVGL kiosk UI (LIVE/CHALLENGE/EXPERT)
    └── ui.h
```

## Protocol note (this revision)

`esp_link_proto.h` gained a `rail_state` byte in `EspTelemetry_t` (reusing the
old pad byte — still 56 bytes, the static assert holds) and renamed the dead
`INDEX_SEARCH` message (0x24) to `ZERO_UPRIGHT` (the onboard absolute encoder
removed index search). The M4 side (`CM4/Core/Src/esp_link.c`) handles
`ZERO_UPRIGHT` and fills `rail_state`. **Reflash both the STM32 M4 and the
ESP32** after pulling this — the wire layout changed.

## Display bring-up (fixed 2026-12-12, not yet run on the board)

Built with `pio run` on pioarduino 53.03.13 (Arduino-ESP32 3.1.3). Not yet
flashed. What changed, all from the board schematic and Waveshare's ESP-IDF
demo `08_lvgl_Porting`:

- **RGB pins:** R1 is GPIO2. The old map had GPIO9, which is the touch I2C
  clock.
- **CH422G expander:** backlight (EXIO2), LCD reset (EXIO3) and touch reset
  (EXIO1) are expander outputs, not GPIOs. `Display_Init()` now sets them up.
  It keeps SD_CS (EXIO4) high, and USB_SEL (EXIO5) low so the USB-C "USB"
  port stays the log port.
- **GT911 address:** the touch controller is reset with INT (GPIO4) held low,
  which selects address 0x5D. The driver polls it.
- **Panel:** the demo's timings (16 MHz pixel clock, porches 4/8/8, pixel
  clock active-low) and its 10-line bounce buffers.
- **Numbers:** `LV_SPRINTF_USE_FLOAT 1` in `lv_conf.h`. Without it every
  `%.1f` label printed a literal "f".

If the screen stays dark or the colours are scrambled, use FIRST_USE.md's
Arduino IDE route to confirm the hardware first.

## Versioning

If you change `esp_link_proto.h` here, **also** update
`H7_M4_ETH_ODrive/Common/Inc/esp_link_proto.h` and rebuild M4. The
`_Static_assert` size checks on both sides catch most accidental drift.
