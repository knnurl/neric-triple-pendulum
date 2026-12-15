# Joint link simulation

Runs the real joint node and display receiver code on the PC, against
simulated hardware and a simulated STM32. No boards needed.

```
tools/joint_link_sim/run.sh            # 20 s run with all the checks; exit 0 = pass
tools/joint_link_sim/run.sh current    # 8 s against an M4 without the 0x30 handler (before 2026-12-12)
```

You need Windows, LLVM `clang++` (`CXX=` to override) and Python 3 (`PY=` to
override). Logs and reports are written to `build/`.

The 20 s run is real time on the PC. On a busy machine (for example with a
firmware build running alongside) the display's forward queue can drop a
packet and fail that one check; on 2026-12-14 that happened once in five runs.
Run it again on a quiet machine before treating it as a regression.

| Part | What runs |
|---|---|
| Node | `ESP32C3_JointNode/src/main.cpp` and `as5047p.cpp`, unchanged, ticking at 1 kHz in real time |
| Sensors | Two register-level AS5047Ps (`sim_platform.cpp`). Joint 2 swings 150 + 100 sin(pi t) deg; joint 3 turns at 4 rev/s. |
| Radio | 350 to 500 us latency and 1 % random loss, plus scripted events (below) |
| Display | `ESP32_Display_JointRx/src/joint_rx.cpp` (forwarding on) and `uart_link.cpp`, unchanged |
| STM32 | `tools/esp_link_sim.py` over TCP in place of USART2 |

The node's clock runs 40 ppm fast with an offset. That lets the test show
whether sample times depend on the two clocks agreeing.

**Scripted events**

| Time | Event |
|---|---|
| 5 s | 2 packets lost in a row; nothing should be lost |
| 7 s | 4 packets lost in a row; 2 samples gone |
| 9 s | a 25 ms outage |
| 11 s | joint 2 magnet weak for 0.5 s |
| 13 s | joint 3 sensor unplugged for 0.3 s |
| 14 s | one flipped bit on a joint 2 reply |
| 15 s | a second node talking for 0.2 s |
| 16 s | a malformed packet |
| 17 s | a duplicate packet |
| 3 s | 10 UI commands sent while frames are being forwarded |

**M4 handler unit test.** `run.sh` first builds `m4_joint_test.c` against the
real `CM4/Core/Src/joint_link.c`, the M4's frame 0x30 handler, and runs it.
It checks:
- the sample-time arithmetic;
- samples recovered from the repeats, and the ones counted lost;
- duplicates and late copies;
- node restarts and rejected frames;
- the ring wrap and the clock wrap.

**Shared files.** `run.sh` first checks that every copy of
`joint_radio_proto.h`, and the receiver's `joint_rx.cpp`/`.h` and
`esp_link_proto.h`, match their originals byte for byte.

**Base receiver framing test.** `receiver_uart_test.cpp` builds the cart
receiver's own `uart_link.cpp`, unchanged, with `HardwareSerial` replaced by a
byte capture. It checks `UartLink_Begin()` (2 Mbaud, 8N1, TX on GPIO21, no RX),
then sends 40 frames through a wrapping DMA ring into the real M4 parser and
`joint_link.c`: 43 bytes a frame, header `AA 55 30 26`, every sample published
once, raw values intact, times exact to the microsecond, RSSI carried through.

**Cart UART parser test.** `m4_joint_uart_test.c` sends 30 joint frames at
2 Mbaud through a 512-byte DMA ring that wraps, into the real
`CM4/Core/Src/joint_uart_rx.c` and `joint_link.c`. Between the frames:
- junk bytes;
- one frame with a bad CRC, whose sample comes back from the next frame's
  repeat;
- one frame of another type.

Every published sample time must equal the node's true sample time to the
microsecond. Result: 16 of 16 exact, nothing lost.

**STM32 chain test.** `m7_joint_est_test.c` feeds frames through the real M4
handler into the real M7 estimator (`CM7/Core/Src/joint_est.c`). The node
samples every 1 ms with jitter and the M7 ticks on its own phase. Motion:
joint 2 swings as a 1.5 Hz sine; joint 3 turns steadily and wraps past ±π.
Results on 2026-12-12:
- **Angle at the sample time:** within half a count, 0.00019 rad.
- **Delay compensation:** `phi_now` is within 0.0007 rad of the true angle
  at the tick, against 0.0079 rad without the carry-forward.
- **Rate through the wrap:** no bias; quantisation noise peaks at 0.02 rad/s.
- **Faults:** invalid 10 ms into a radio gap and valid again after it. A
  faulty joint 3 doesn't invalidate joint 2.
- **M7 stall:** a skipped stretch of ticks shows up as missed samples.
- **Zeroing:** after Zero θ, `phi` reads the change from the zeroed pose.

**Rate filter comparison.** The chain test runs twice, with the Kalman filter
(the default) and with the old Butterworth, so every run prints both.

**Cart brake test.** `m7_cart_brake_test.c` runs `CM7/Core/Src/cart_brake.c`,
the controlled cart stop, against a 3 kg cart model on both input paths.
Results on 2026-12-12:
- **Torque path:** from 12 rev/s (0.86 m/s) it stops in 58 ms and 16 mm.
- **Accel path:** at 40 rev/s², the same stop takes 318 ms and 124 mm.
- **Opposing push:** a cart that something keeps pushing hands over at 500 ms.

**What it checks**

The harness compares the display's counters with what the radio actually did:
packets, losses, unrecoverable samples, outages, node changes, malformed
packets, queue drops, and STM32 telemetry arriving.

The simulated STM32 checks:
- CRCs;
- that repeated samples match;
- that no foreign frames were forwarded;
- that missing samples equal the display's count;
- the bad and weak flag counts;
- joint 2's angle against the truth;
- that the rebuilt sample times don't drift with the node's clock.

**What it can't tell you:**
- real radio loss and latency;
- whether the 24 Mbit/s rate takes effect;
- SPI signal integrity;
- RGB panel interaction;
- FreeRTOS priorities on the chips.

The bench test in `ESP32C3_JointNode/README.md` covers those.
