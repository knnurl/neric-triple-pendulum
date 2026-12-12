# Joints 2 and 3 over the radio

Joints 2 and 3 have no slip rings. A small radio node on link 2 reads both
encoders and sends the angles to the cart by ESP-NOW. This page ties together
the firmware, wiring, timing, settings, checks and bring-up. Details live in
the READMEs it links to.

## The path

```
link 2                     display board                    STM32H755
XIAO ESP32C3  --ESP-NOW-->  ESP32-S3 (Waveshare 4.3)  --UART-->  M4  --shared RAM-->  M7
2x AS5047P      1 kHz       shows them, forwards        921600   joint_link.c          joint_est.c
(SPI)           broadcast   them as frame 0x30          baud     timestamps samples    angle, rate, valid
```

| Part | Firmware | What it does |
|---|---|---|
| Node | [ESP32C3_JointNode](../ESP32C3_JointNode) | Reads both encoders at 1 kHz. Broadcasts one packet per sample, holding the newest sample and the two before it, each with its age. |
| Display | [ESP32_Display_JointRx](../ESP32_Display_JointRx) | Receives on core 0. Shows the angles and link state on the EXPERT page. Forwards each packet to the STM32. |
| M4 | `CM4/Core/Src/joint_link.c`, `esp_link.c` | Gives every sample a time on the shared clock. Recovers samples from the repeats. Publishes `g_shared.joint_ring[]`. |
| M7 | `CM7/Core/Src/joint_est.c` | Kalman filter per joint: angle, rate, angle carried to now, valid flag. |
| Panel | `matlab/pendulum_panel.m` | Radio chip (rate, losses, RSSI, stale); draws all three links. |
| Tests | [tools/joint_link_sim](../tools/joint_link_sim) | Runs everything above except the radio hardware on the PC. |

The packet format is in `joint_radio_proto.h`, byte-identical in
`ESP32C3_JointNode/include`, `ESP32_Display_JointRx/include` and `Common/Inc`.

## Timing: ages, not clock sync

The boards never sync their clocks. Each sample carries its **age** when the
node sent it. The display adds its own forwarding delay (`fwd_us`). The M4
stamps the frame's last byte on the shared clock (TIM5, 1 MHz, readable by
both cores) and works back:

```
t_sample = t_frame_end - 467 us (43-byte frame on the UART) - fwd_us
                       - JOINT_RADIO_LATENCY_US - age_us
```

Only the radio latency is not measured per packet; it is a constant (see
bring-up step 5). Ages are a few ms, so crystal drift adds well under 1 µs.
In the simulation, with the node's clock deliberately 40 ppm off, the
rebuilt times drifted by 0.5 µs/s.

The M7 runs a constant-velocity Kalman filter per joint over the samples' own
times. It then carries the angle forward by the age (about 1 to 2 ms) to the
current tick (`phi_now`).

## Wiring

**Node (XIAO ESP32C3 on link 2).** D8 SCK, D9 MISO, D10 MOSI, D1 CSn joint 2,
D2 CSn joint 3, 3V3 and GND to both AS5047P boards; the u.FL antenna must be
fitted. Joint 3's board is about 300 mm away: twist each signal with a ground.
[More](../ESP32C3_JointNode/README.md#wiring).

**Display to STM32.** This board has no UART header. GPIO15/16 are its RS485
port and GPIO43/44 its USB-serial chip:

| Display | | Nucleo |
|---|---|---|
| GPIO43 (TX): wire soldered on R97, CH343 side | → | PD6 USART2_RX |
| GPIO6 (RX): Sensor AD header J6 pin 3 | ← 1 kΩ ← | PD5 USART2_TX |
| J6 pin 2 GND | | GND |

[More](../ESP32_Display_JointRx/README.md#wiring-to-stm32).

## Settings

| Setting | Where | Default | Notes |
|---|---|---|---|
| `JR_CHANNEL` | `joint_radio_proto.h` (all copies) | 1 | Change in every copy if the channel is busy. |
| `JOINT_NODE_MAC` | display `joint_rx.h` | A8:46:74:DD:EC:08 | The node's boot line prints it. All zeros: take the first node heard. |
| `JOINT_FORWARD_TO_STM32` | display `joint_rx.h` | 1 | 0 only for STM32 firmware older than the 0x30 handler. |
| `JOINT_RADIO_LATENCY_US` | `CM4/Core/Inc/joint_link.h` | 300 | **Estimate.** Measure it (bring-up step 5). |
| `JOINT_EST_SIGN_2`, `_3` | `CM7/Core/Inc/joint_est.h` | +1 | **Check on the bench** (step 4). |
| `JOINT_EST_KF`, `_KF_Q` | `joint_est.h` | Kalman, Q = 3 | Q trades rate lag for rate noise (table in the header). |
| `JOINT_EST_STALE_US` | `joint_est.h` | 10 ms | No good sample for this long: joint invalid. |
| `CTRL_USES_JOINTS_23` | `CM7/Core/Inc/cart_brake.h` | 0 | **Set to 1 with the triple controller.** Arming then needs valid, zeroed joints, and joint loss ends the run with a controlled cart stop. |
| `CART_BRAKE_ON_ABORT` | `cart_brake.h` | 0 | 1: every abort that still has cart states brakes instead of coasting. |
| `AS5047P_NUM_ENC` | `CM7/Core/Inc/as5047p.h` | 1 | SPI reads only link 1's encoder. |

## Watching it

- **Node:** USB serial, one line a second. It shows samples/s, tick jitter,
  send errors, "air" (send to sent callback), and each joint's angle, AGC and
  flags.
- **Display:** the EXPERT page's "JOINTS 2 + 3 RADIO" block, and a `jr ...` line
  a second on its USB serial. That line has losses, outages over 10 ms, gaps,
  delivery jitter, RSSI and foreign packets.
- **MATLAB panel:** the Radio chip shows "1000/s · −45 dBm" when healthy,
  "lost" in amber, and "stale"/"sensor bad" in red. Telemetry is now 118 bytes;
  the panel and `pendulum_gui.m` also take the old 106. `pendulum_monitor.m`
  still expects 76 bytes and was already out of date.

## Bring-up, in order

1. **Flash.** The node (done 2026-12-12). The display (`ESP32_Display_JointRx`).
   **Both** STM32 cores: the shared memory and the telemetry grew.
2. **Display first light.** If the screen stays dark, prove the hardware with
   Waveshare's demo first ([FIRST_USE.md](../ESP32_Display_JointRx/FIRST_USE.md)).
3. **Radio bench test, one hour**, node on its battery where link 2 will be.
   Log the display's USB serial. Pass: lost samples 0, outages 0. Measure the
   node's current.
4. **Signs.** Hold link 1 still and tip link 2 towards the rail's far end:
   joint 2 must read positive, as θ1 does. Same for link 3. Otherwise set
   `JOINT_EST_SIGN_2/3` to −1.
5. **Radio latency.** Mount a radio encoder's magnet on the same turning shaft
   as the wired joint 1 encoder. Log both, fit the time offset between the
   two angle streams, and set `JOINT_RADIO_LATENCY_US` to it.
6. **Zero.** Hold the whole chain straight up and press Zero θ. That zeroes
   link 1 and joints 2 and 3.
7. **Triple controller.** Set `CTRL_USES_JOINTS_23` to 1 when it exists.
   Retune `JOINT_EST_KF_Q` with its gains.

## Measured so far

- **Node hardware** (XIAO, 2026-12-12, no encoders fitted):
  - 1000 samples/s, ticks 994 to 1006 µs, 0 send errors;
  - "air" averages about 270 µs, so the 24 Mbit/s rate is in effect (at
    1 Mbit/s it can't be under about 1 ms);
  - absent encoders read BAD, as designed.
- **Simulation** (`tools/joint_link_sim/run.sh`), with loss, outages, sensor
  faults, a foreign node and bad packets:
  - every counter matches the radio's truth;
  - the rebuilt sample times don't drift with the node's clock;
  - joint 2's angle is within 0.02° of the truth.
- **STM32 chain** (real M4 handler into real M7 estimator):
  - angle within half a count;
  - `phi_now` within 0.0007 rad of the truth (0.0079 rad without the carry);
  - rate error on a 1.5 Hz swing 0.10 rad/s with the Kalman filter, against
    0.19 with the old Butterworth.
- **Cart brake** (model): from 0.86 m/s it stops in 58 ms and 16 mm on the
  torque path.

## Known limits

- **The display is on the control path.** A display crash or reboot is an
  outage, and an outage stops the run. A dedicated receiver XIAO would take
  the display off that path. The broadcast already lets both listen.
- **The radio latency is still an estimate**, and the joint signs are unchecked.
- **The node has no battery monitoring** yet: a flat cell shows as an outage.
- **No hardware run of the display or the STM32 side yet.**
