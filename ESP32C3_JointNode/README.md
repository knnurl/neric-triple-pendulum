# Joint node: joints 2 and 3 over ESP-NOW

Firmware for the **Seeed XIAO ESP32C3** that rides on link 2. It reads the
joint 2 and joint 3 AS5047P encoders at 1 kHz and broadcasts each sample over
ESP-NOW. The cart receiver ([../ESP32C3_CartReceiver](../ESP32C3_CartReceiver))
forwards every packet to the STM32; the display ESP32-S3
([../ESP32_Display_JointRx](../ESP32_Display_JointRx)) hears the same broadcast
and shows it. The whole path: [../docs/JOINTS_RADIO.md](../docs/JOINTS_RADIO.md).

## How it works

- A hardware timer ticks at 1 kHz. A task above the Wi-Fi task's priority
  reads both sensors (four 16-bit SPI frames, under 50 us) and calls
  `esp_now_send()`.
- **One packet per sample, each carrying the newest sample and the two before
  it.** One or two lost packets in a row lose no data. The packet format is in
  [include/joint_radio_proto.h](include/joint_radio_proto.h), shared
  byte-for-byte with the cart receiver, the display and the STM32.
- **Broadcast with no ACK and no retries.** A late sample is worth less than
  the next one. Broadcast also means the node doesn't need the receivers' MACs.
- **24 Mbit/s.** At the 1 Mbit/s default, each packet takes about 1 ms on air,
  which would fill the channel at 1 kHz. At 24 Mbit/s it takes about 50 us.
- **No clock sync.** Each sample carries its age when it was sent (`age_us`).
  The STM32's M4 works out sample time as arrival time minus a fixed link
  latency, measured once, minus the age. Ages are only a few ms long, so drift
  between the two crystals adds well under 1 us. This replaces the 1 Hz sync
  beacon in the earlier joint page.
- **Each angle is fresh.** Frame 1 asks for the angle and frame 2 reads it
  back, so the angle is never one call old. Frame 2 also asks for DIAAGC, or
  ERRFL after an error flag, which keeps the diagnostics running every
  sample. They lag the angle by 1 ms.
- **Every sample carries validity flags.** `JR_RAW_BAD` covers:
  - bad parity;
  - an error flag;
  - the offset loop not yet settled;
  - a CORDIC overflow;
  - no sensor answering.

  `JR_RAW_WEAK` means the magnet field is out of range (MAGH or MAGL).

## Wiring

| XIAO pad | GPIO | Signal | To |
|---|---|---|---|
| D8 | 8 | SCK | CLK on both AS5047P boards |
| D9 | 9 | MISO | MISO on both (internal pull-up on) |
| D10 | 10 | MOSI | MOSI on both |
| D1 | 3 | CS | CSn, joint 2 |
| D2 | 4 | CS | CSn, joint 3 |
| 3V3, GND | | | both boards |

- **3.3 V operation:** the AS5047P boards must be set up for 3.3 V (VDD3V3
  tied to VDD on the breakout). Check your boards.
- **Strapping pins:** GPIO8 and GPIO9 are strapping pins. They are safe here
  because the sensors hold MISO in tri-state while CSn is high, so the board
  boots normally. Keep GPIO2 (D0) free.
- **Joint 3 wiring:** the joint 3 board sits at the far end of link 2, about
  300 mm away. Use twisted pairs, each signal twisted with a ground. The bus
  runs at 4 MHz, against the sensor's 10 MHz maximum, for margin over that
  run (`kSpiHz` in `src/main.cpp`).
- **Antenna:** the u.FL antenna must be connected. Without it the range is
  centimetres.

## Build and flash

```
cd ESP32C3_JointNode
pio run -t upload
pio device monitor
```

Pinned to pioarduino 53.03.13 (Arduino-ESP32 3.1.3, ESP-IDF 5.3.2). The
ESP-NOW send callback changes signature in ESP-IDF 5.5.

## Status line (USB serial, once a second)

Measured on the XIAO, 2026-12-12, with no encoders fitted (both read BAD):

```
     7s  1002/s  tick 999..1001 us  work max 258 us  send err 0  air avg 272 max 863 us
        J2  BAD  359.98 deg  agc 255  bad 1002  weak 1002  COF MAGH MAGL FRERR INVCOMM PARERR
        J3  BAD  359.98 deg  agc 255  bad 1002  weak 1002  COF MAGH MAGL FRERR INVCOMM PARERR
```

| Field | Meaning |
|---|---|
| `1000/s` | Samples taken in the last second. |
| `tick` | Shortest and longest time between timer ticks. This is the sampling jitter. |
| `work max` | Time from the tick to `esp_now_send()` returning. Measured: about 260 us, mostly inside `esp_now_send()`. That's a quarter of each tick at top priority, which is fine. |
| `send err` | Times `esp_now_send()` refused a packet, usually because the radio queue was full. |
| `air` | Time from `esp_now_send()` to the send callback. **It shows whether the 24 Mbit/s rate took effect.** At 1 Mbit/s it can't be under about 1 ms. Measured: 270 us on average, so it took effect. |
| `agc` | AS5047P gain. Mid-range (about 40 to 200) means a good magnet gap. 255 with `MAGL` means the field is too weak, the link 1 fault from 2026-12-11. |
| `not-settled` | LF = 0. The offset loop hasn't finished, or no sensor is answering (all zeros). |

## Simulation (no boards)

`tools/joint_link_sim/run.sh` builds this firmware's `main.cpp` and
`as5047p.cpp`, unchanged, for the PC. It runs them against simulated AS5047Ps,
a lossy radio, the display receiver and a simulated STM32, then checks every
count and angle. See [../tools/joint_link_sim/README.md](../tools/joint_link_sim/README.md).

## Bench test before building it into link 2

The joint page asks for an hour of loss and delay data before the design is
trusted.

1. Flash the node and the cart receiver. Power the node from its LiPo, not
   USB, and put it where link 2 will be relative to the cart receiver (next
   to the Nucleo).
2. Log the cart receiver's serial output for an hour:
   `pio device monitor -d ../ESP32C3_CartReceiver > joints_1h.log`.
3. From the last line, read:
   - `lost (samples ...)` **must be 0**;
   - `outages` (gaps of 10 ms or more, the controlled-stop trigger) **must be 0**;
   - `gap max` should stay below about 3 ms;
   - `spread`, the delivery jitter, includes up to about 50 us of crystal drift
     per second.
4. Repeat with the lab Wi-Fi busy. If one channel is crowded, change
   `JR_CHANNEL` in every copy of `joint_radio_proto.h` (node, cart receiver,
   display, `Common/Inc`) and rebuild the three ESP32 firmwares.

Battery: measure the node's current. The joint page estimate is about 110 mA,
or 2 to 3 h on the 300 mAh cell, but it hasn't been measured.
