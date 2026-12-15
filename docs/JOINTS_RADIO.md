# Joints 2 and 3 over the radio

Joints 2 and 3 have no slip rings. A small radio node on link 2 reads both
encoders and broadcasts the angles by ESP-NOW. A receiver beside the STM32,
on the fixed base at the motor end, forwards them to the STM32, and the
display shows them. This page ties together the firmware, wiring, timing,
settings and checks. The bring-up
order for the whole rig is in [BRINGUP.md](BRINGUP.md).

## The path

Where this sits in the whole rig: [detailed diagram](img/system_detailed.svg).

```
link 2                 base, motor end                        STM32H755
C3 Super Mini ESP-NOW  C3 Super Mini (base receiver) USART6   M4                     M7
2x AS5047P  --------->  forwards every packet as    ------->  joint_uart.c        joint_est.c
(SPI), 1 kHz  broadcast frame 0x30, one way         2 Mbaud   joint_link.c  ---->  angle, rate,
              |                                     PC7       timed samples        valid
              |                                                g_shared.joint_ring
              +------>  display ESP32-S3: shows joints 2 + 3 (EXPERT page); its own
                        console link to the STM32 (USART2) carries status and buttons only
```

| Part | Firmware | What it does |
|---|---|---|
| Node | [ESP32C3_JointNode](../ESP32C3_JointNode) | Reads both encoders at 1 kHz. Broadcasts one packet per sample: the newest sample and the two before it, each with its age. |
| Base receiver | [ESP32C3_CartReceiver](../ESP32C3_CartReceiver) | Hears the node and forwards every packet to the STM32 at 2 Mbaud, one way. Logs link statistics. |
| Display | [ESP32_Display_JointRx](../ESP32_Display_JointRx) | Hears the same broadcast and shows it. Forwarding is off by default. |
| M4 | `CM4/Core/Src/joint_uart.c`, `joint_uart_rx.c`, `joint_link.c` | USART6 + DMA, per-byte timestamps, frames into timed samples in `g_shared.joint_ring[]` |
| M7 | `CM7/Core/Src/joint_est.c`, `cart_brake.c` | Kalman filter per joint: angle, rate, angle carried to now, valid. Plus the joint guard and controlled stop for the triple controller. |
| Panel | `matlab/pendulum_panel.m` | Radio chip (rate, losses, RSSI, stale); draws all three links |
| Tests | [tools/joint_link_sim](../tools/joint_link_sim) | Runs all of the above except the radio hardware on the PC |

Shared files, byte-identical everywhere they appear:
- `joint_radio_proto.h`: in the node, the receiver, the display and `Common/Inc`;
- `joint_rx.cpp`/`.h`: in the receiver and the display.

## Timing: ages, not clock sync

The boards never sync their clocks:
- **Node:** each sample carries its **age** when the node sent it.
- **Receiver:** it adds its own forwarding delay (`fwd_us`).
- **M4:** it stamps the frame's last byte on the shared clock (TIM5, 1 MHz,
  readable by both cores) and works back:

```
t_sample = t_frame_end - frame_us - fwd_us - JOINT_RADIO_LATENCY_US - age_us
frame_us = 215 us at 2 Mbaud (base receiver), 467 us at 921600 (display path)
```

**Only one number isn't measured per packet:** the radio latency, a constant
(see the bring-up). Ages are a few ms, so crystal drift adds well under
1 µs. In the simulation, with the node's clock deliberately 40 ppm off, the
rebuilt times drifted by 0.5 µs/s.

**Both paths at once:** if the display and the receiver both forward,
`joint_link` publishes each sample once, from whichever frame arrives first.
Keep one path forwarding, so one latency constant applies.

**On the M7:** a constant-velocity Kalman filter per joint runs over the
samples' own times. It then carries the angle forward by the age (about
1 ms with the receiver) to the current tick (`phi_now`).

## Wiring

**Node (ESP32-C3 Super Mini on link 2, MAC 3C:DC:75:3B:82:18):**
- D8 SCK, D9 MISO, D10 MOSI to both AS5047P boards;
- D1 to CSn on joint 2's board, D2 to CSn on joint 3's;
- 3V3 and GND to both boards;
- keep the chip antenna clear of metal;
- joint 3's board is about 300 mm away, so twist each signal with a ground.

[More](../ESP32C3_JointNode/README.md#wiring).

**Base receiver (ESP32-C3 Super Mini next to the Nucleo, MAC A8:46:74:DD:EC:08):**

| Super Mini | Nucleo | |
|---|---|---|
| D6 (TX) | PC7, USART6_RX: CN7 pin 11 (D21) | data, one way |
| GND | GND | |
| 5V | 5V | about 100 mA; unplug this before using the board's USB |

**Display console (only status and buttons now).** This board has no UART
header:

| Display | | Nucleo |
|---|---|---|
| GPIO43 (TX): wire soldered on R97, CH343 side | → | PD6 USART2_RX |
| GPIO6 (RX): Sensor AD header J6 pin 3 | ← 1 kΩ ← | PD5 USART2_TX |
| J6 pin 2 GND | | GND |

## Settings

| Setting | Where | Default | Notes |
|---|---|---|---|
| `JR_CHANNEL` | `joint_radio_proto.h` (all copies) | 13 | Channels 1, 6 and 11 held packets up 10-20 ms on the bench (busy Wi-Fi). Change in every copy. |
| `JR_CART_UART_BAUD` | `joint_radio_proto.h` | 2 000 000 | Exact on both ends. Change both if you change it. |
| `JOINT_NODE_MAC` | `joint_rx.h` (receiver and display) | 3C:DC:75:3B:82:18 | The node's boot line prints it. All zeros: take the first node heard. |
| `JOINT_FORWARD_TO_STM32` | `joint_rx.h` | display 0, receiver 1 (`platformio.ini`) | Set the display to 1 only to run without the base receiver. |
| `JOINT_RADIO_LATENCY_US` | `CM4/Core/Inc/joint_link.h` | 300 | **Estimate.** Measure it. |
| `JOINT_EST_SIGN_2`, `_3` | `CM7/Core/Inc/joint_est.h` | +1 | **Check on the rig.** |
| `JOINT_EST_KF`, `_KF_Q` | `joint_est.h` | Kalman, Q = 3 | Q trades rate lag for rate noise (table in the header). |
| `JOINT_EST_STALE_US` | `joint_est.h` | 10 ms | No good sample for this long: joint invalid. |
| `CTRL_USES_JOINTS_23` | `CM7/Core/Inc/cart_brake.h` | 0 | **Set to 1 with the triple controller.** Arming then needs valid, zeroed joints, and joint loss ends the run with a controlled cart stop. |
| `CART_BRAKE_ON_ABORT` | `cart_brake.h` | 0 | 1: aborts that still have cart states brake instead of coasting. |
| `AS5047P_NUM_ENC` | `CM7/Core/Inc/as5047p.h` | 1 | SPI reads only link 1's encoder. |

## Watching it

- **Node:** USB serial, one line a second. It shows samples/s, tick jitter,
  send errors, "air" (send to sent callback), and each joint's angle, AGC and
  flags.
- **Base receiver and display:** a `jr ...` line a second on USB serial,
  with losses, outages over 10 ms, gaps, delivery jitter, RSSI and foreign
  packets. The display also has a "JOINTS 2 + 3 RADIO" block on the EXPERT
  page.
- **MATLAB panel:** the Radio chip shows "1000/s · −45 dBm" when healthy,
  "lost" in amber, and "stale"/"sensor bad" in red. It's built from what the
  STM32 actually received. Telemetry is now 118 bytes; the panel and
  `pendulum_gui.m` also take the old 106. `pendulum_monitor.m` still
  expects 76 bytes and was already out of date.

## Measured so far

- **Node hardware** (2026-12-12, 24 Mbit/s, no encoders fitted):
  - 1000 samples/s, ticks 994 to 1006 µs, 0 send errors;
  - "air" averages about 270 µs, so the 24 Mbit/s rate is in effect (at
    1 Mbit/s it can't be under about 1 ms);
  - absent encoders read BAD, as designed.
- **Radio on the bench** (2026-12-15, ESP32-C3 Super Minis, roles swapped):
  - at the default ~20 dBm TX power nothing was received; capped at 8.5 dBm;
  - 24 and 12 Mbit/s lost 15 to 90% of packets, 6 Mbit/s a few percent;
  - channels 1, 6 and 11 held packets up 10 to 20 ms (busy Wi-Fi), channel 13
    about 3 ms;
  - result on channel 13: about 1000 packets/s, about 1 lost per second, no
    samples lost, worst gap 4 to 12 ms, RSSI -60 dBm. The signal moved by
    25 dB with board placement: test again on the rig (R1, R3).
  - The display hears the node too, but loses 20 to 65% of packets (its RGB
    screen and Wi-Fi clash); fine for showing the joints, not for control.
- **Simulation** (`tools/joint_link_sim/run.sh`), with loss, outages, sensor
  faults, a foreign node and bad packets:
  - every counter matches the radio's truth;
  - the rebuilt sample times don't drift with the node's clock;
  - joint 2's angle is within 0.02° of the truth.
- **Cart UART parser** (real `joint_uart_rx.c` + `joint_link.c`, 2 Mbaud,
  wrapping DMA ring, junk, a bad-CRC frame): every sample time exact to the
  microsecond, nothing lost.
- **STM32 chain** (real M4 handler into real M7 estimator):
  - angle within half a count;
  - `phi_now` within 0.0007 rad of the truth (0.0079 rad without the carry);
  - rate error on a 1.5 Hz swing 0.10 rad/s with the Kalman filter, against
    0.19 with the old Butterworth.
- **Cart brake** (model): from 0.86 m/s it stops in 58 ms and 16 mm on the
  torque path.

## Known limits

- **Run on hardware so far:** node, base receiver and display (bench,
  2026-12-15), STM32 firmware flashed; the receiver is not yet wired to PC7.
- **The radio latency is still an estimate**, and the joint signs are unchecked.
- **The node has no battery monitoring** yet: a flat cell shows as an outage.
  The plan is a divider to A0, in the node README.
