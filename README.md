# NERIC Triple Inverted Pendulum

**A cart on a linear rail that balances a pendulum (starting with one link, built to scale to three), driven by a dual-core STM32H755 and an ODrive S1 motor controller.**

The classic inverted pendulum, taken seriously as an engineering system: real-time control on bare metal, a clean split between the fast control core and the communications core, system identification performed *on the physical rig* rather than from CAD guesses, and a safety envelope designed so the machine fails gracefully instead of fighting itself.

```
                ●
                 \
                  O   ← link 3
                 /
                O     ← link 2
                 \
                  O   ← link 1
          ________|________
         |     ▓▓▓▓▓▓▓     |   ← cart
      ═══╧═════════════════╧═══   ← linear rail (ODrive S1 motor + belt)
         home              far
```

*Three rigid links, hinged end to end, balanced above one moving cart. The motor slides the cart left and right to hold the whole articulated pole upright: first one link, then two, then all three.*

---

## What makes this interesting

Balancing one pendulum is a textbook exercise. What this project is actually about:

- **A real dual-core architecture.** The Cortex-M7 does nothing but real-time control and safety at 5 kHz. The Cortex-M4 does nothing but talk to the outside world. They share a single 4 KB lock-free region in SRAM and never step on each other.
- **Identify the plant, don't assume it.** Motor torque constants, cart friction, link inertia: all fitted from experiments on the actual hardware. Gains ship as **zero**; the controller physically refuses to arm until real, measured values are pasted in.
- **Safety as a first-class citizen.** Arm gates *refuse* rather than warn. Aborts *coast* (cut torque, let the cart freewheel) rather than fight the mechanics. Every torque command is clamped in firmware regardless of what the host asked for. Layered rail limits (soft clamp, then power cut, then a physical switch and foam stop), each independent of the last.
- **A staged plan, honestly executed.** One link first, balancing before swing-up, with the whole thing instrumented so a bench session finds *physics* bugs, not integration bugs.

---

## How it works

```
   MATLAB (offline brain + live console)        STM32H755              ODrive S1
   ┌────────────────────────────┐   UDP     ┌─────────────────────-───┐   FDCAN
   │ system-ID   →  fit  → LQR   │  ────►   │  CM4  (FreeRTOS)        │   1 Mbps
   │ design      →  paste gains  │  ◄────   │  Ethernet · UART · CAN  │  ┌────────┐
   │ live dashboard + tuning     │          │  supervision only       │  │ motor  │
   └──────────────┬─────────────┘           ├──── g_shared (4 KB) ────┤  │ + belt │
                  │                         │  lock-free, D2 SRAM     │  └───▲────┘
   a human pastes the fitted gains          ├─────-───────────────────┤      │
   into the firmware headers, once  ──────► │  CM7  (bare metal)      │──────┘
                                            │  5 kHz control loop     │  torque or
   ESP32-S3 touch console ── UART ──►       │  estimator · LQR ·      │  velocity
   (public demo + physical fader)           │  swing-up · sys-ID      │  command
                                            └──────-──────────────────┘
```

**Boards and data flow.** The detailed version adds pins, rates, messages and firmware modules: [docs/img/system_detailed.svg](docs/img/system_detailed.svg).

![Boards and data flow](docs/img/system_simple.svg)

**The M7 owns everything that must not miss a deadline.** A 5 kHz timer interrupt reads link 1's encoder, takes joints 2 and 3 from the radio samples the M4 has timed, estimates the state (cart position and velocity, each joint's angle and rate), runs the controller (estimator and controller at 1 kHz), and streams a command to the motor over CAN on every tick. That same command stream doubles as the motor's watchdog feed: if the M7 ever stops, the motor stops. The M7 in turn watches the other side: a run the panel drives (remote jog, balance, swing-up, system ID) stops if the panel's packets, keepalive included, stop for 0.5 s, and every run stops if the M4's heartbeat stalls for 0.3 s.

**The M4 owns everything that talks.** Six FreeRTOS tasks handle UDP telemetry to MATLAB (100 Hz), the command channel, a high-rate logging stream for system identification, the UART link to the demo console, the UART from the base receiver that carries joints 2 and 3, and a heartbeat-gated hardware watchdog. It runs **zero** control math.

**They meet in one place.** A single 4 KB struct (`g_shared`) lives in a shared SRAM bank, mapped into both cores. Every field has exactly one writer; commands cross as one-shot handshake flags; the logging ring is single-producer/single-consumer and lock-free. No mutexes on the real-time side, ever.

---

## The control approach

The strategy is deliberately conservative and staged, anchored in two papers (see [References](#references)):

1. **Balance before swing-up.** Hold an already-upright link steady first. Swing-up (pumping a hanging link to the top) comes only once balance is boringly reliable.
2. **System identification on the rig.** Free-swing, step, and chirp experiments drive a grey-box fit of the plant; an LQR is then designed against the *fitted* model and verified in a nonlinear simulation with the real firmware's torque clamp before a single gain reaches the hardware.
3. **Two input paths, one flag.** The default commands motor **torque**. A compile-time option commands **cart acceleration** through the ODrive's velocity loop instead, which makes cart mass and friction drop out of the model entirely, so free-swing data alone is enough to fit. The firmware supports both; the choice is a one-line switch.

Gains are **pasted by a human, not streamed**: the running machine has no dependency on the host, and every gain change is a deliberate, auditable step.

---

## Hardware

| Part | Detail |
|---|---|
| **Controller** | NUCLEO-H755ZI-Q, STM32H755 dual-core (Cortex-M7 @ 400 MHz + Cortex-M4 @ 200 MHz). The CubeIDE project targets the STM32H745ZI: same pins and peripherals, the H755 adds hardware crypto, and the firmware runs on it unchanged. |
| **Motor drive** | ODrive S1 (firmware 0.6.11), torque/velocity over CANSimple @ 1 Mbps, onboard absolute encoder; M8325s motor, 36T GT2 belt (72 mm per motor turn), 48 V supply trimmed to about 45 V, 2 Ω brake resistor |
| **Pendulum encoders** | AS5047P 14-bit magnetic angle sensors, one per joint. Joint 1: SPI to the M7. Joints 2 and 3: read by the joint node on link 2 and sent by radio, so there are no slip rings |
| **Joint radio** | Two ESP32-C3 Super Mini boards: the joint node on link 2 (1S LiPo, ESP-NOW broadcast at 1 kHz, 6 Mbit/s, channel 13) and the base receiver next to the Nucleo (UART to USART6 at 2 Mbaud). See [docs/JOINTS_RADIO.md](docs/JOINTS_RADIO.md) |
| **Host link** | Ethernet, static IP, UDP to a MATLAB dashboard |
| **Demo console** | Waveshare ESP32-S3-Touch-LCD-4.3 (800×480 touch) on USART2, wired to two pads on the board, plus a physical fader for the public to try balancing by hand |
| **Rail safety** | End-stop switches (fail-safe wiring) + soft/hard travel limits + foam end stops |

---

## Pin map

STM32H755 on the NUCLEO-H755ZI-Q. The Cortex-M7 owns the real-time I/O (encoders, motor CAN, rail, operator input); the Cortex-M4 owns the comms links (Ethernet, ESP32 UART).

| Function | Peripheral | Pin(s) | Core |
|---|---|---|---|
| Pendulum encoders | SPI1 | SCK `PA5`, MISO `PA6`, MOSI `PD7`, CS0 `PD14` | M7 |
| ODrive motor link | FDCAN1 @ 1 Mbps | RX `PD0`, TX `PD1` | M7 |
| Rail home-end limit | EXTI (rising) | `PD15` | M7 |
| Rail far-end limit | EXTI (rising) | `PE11` | M7 |
| Rail homing switch | GPIO input (polled) | `PE13` | M7 |
| Operator fader / pot | ADC1 | `PA3` | M7 |
| User button | GPIO | `PC13` | M7 |
| Status LEDs | GPIO | green `PB0`, yellow `PE1`, red `PB14` | M7 |
| Control-loop scope | GPIO | `PE2` (toggles at 5 kHz) | M7 |
| Display console (ESP32-S3) | USART2, 921600 | TX `PD5` → display GPIO6 (J6 pin 3, via 1 kΩ); RX `PD6` ← display GPIO43 (wire on R97) | M4 |
| Joints 2 + 3 (base receiver) | USART6 RX only, 2 Mbaud, DMA1 Stream 2 (set up in `joint_uart.c`, not CubeMX) | RX `PC7` (CN7 pin 11) ← XIAO D6 | M4 |
| Host dashboard | Ethernet (RMII, LAN8742) | static `192.168.1.10` | M4 |

The three rail switches are wired NC-to-GND with internal pull-ups, so an open contact or a broken wire reads high and is fail-safe. The two **end** switches cut power and latch on contact; the inboard **homing** switch (polled during homing) sets the rail zero. Only link 1's encoder is on SPI (`AS5047P_NUM_ENC` 1): joints 2 and 3 come over the radio, see [docs/JOINTS_RADIO.md](docs/JOINTS_RADIO.md). Full detail in [`docs/STM32_pinout.pdf`](docs/STM32_pinout.pdf) (rev 2026-12-14; its source is `docs/STM32_pinout.html`). Page 2 shows where every used pin sits on the Nucleo's headers, from ST's UM2408.

---

## Repository layout

```
CM7/          Cortex-M7 firmware: the real-time control core
  control_loop.c    5 kHz ISR: encoder read, dispatch, motor command, watchdog feed
  state_est.c       [x, ẋ, θ, θ̇] estimator (finite-difference + Butterworth filter)
  joint_est.c       joints 2 + 3 from the radio: Kalman filter, carried over the radio delay
  cart_brake.c      controlled cart stop (armed by CTRL_USES_JOINTS_23 / CART_BRAKE_ON_ABORT)
  balance_ctrl.c    LQR balance controller with arm gate + abort envelope
  swingup_ctrl.c    energy-shaping swing-up with automatic catch → balance handoff
  sysid.c           on-rig excitation generator (chirp / PRBS / step / free swing)
  as5047p.c         encoder driver with live health diagnostics
  odrive.c          ODrive CANSimple protocol
  rail_limits.c     layered rail travel safety
  pot_ctrl.c        button / fader / mode supervision

CM4/          Cortex-M4 firmware: the communications core
  telemetry.c       100 Hz UDP dashboard feed (118 B, with radio-joint health)
  joint_uart.c      USART6 from the base receiver: joints 2 + 3 at 1 kHz
  joint_link.c      radio frames -> timed samples in g_shared.joint_ring
  matlab_rx.c       command channel (validated, per-field)
  idlog_tx.c        1 kHz system-ID logging stream
  esp_link.c        UART link to the ESP32 console
  watchdog.c        heartbeat-gated hardware watchdog

Common/       Shared inter-core contract (g_shared) and wire protocols
matlab/       System-ID logger, grey-box fitter, LQR + swing-up designers, live GUI
ESP32_Display/  LVGL kiosk UI for the public demo console
ESP32_Display_JointRx/  the console plus the joints 2 + 3 radio readout
ESP32C3_JointNode/      link 2 node: reads joints 2 + 3, broadcasts at 1 kHz
ESP32C3_CartReceiver/   base receiver: forwards the joints to USART6
tools/joint_link_sim/   PC simulation and unit tests of the whole joint path
docs/         STM32_pinout.pdf (+ .html source); img/ board and data-flow diagrams;
              BRINGUP.md (start-to-finish bring-up); JOINTS_RADIO.md (joints over the radio)
```

---

## Status

Stage-1 firmware is **complete and continuously compile-checked on both cores**; the project is in **hardware bring-up**. The control chain (estimator, balance, swing-up, system-ID, logging, and the full MATLAB fit/design toolchain) is written and reviewed. The bring-up order, with a pass check for every step, is [docs/BRINGUP.md](docs/BRINGUP.md).

Joints 2 and 3 over the radio (December 2026): the node, the base receiver, the M4 receive path and the M7 joint estimator are written and pass the PC simulation in `tools/joint_link_sim`. The node has run on the bench (1000 samples/s, no send errors). The base receiver has not run on hardware yet, and the STM32 firmware with the radio path has not been flashed.

> This is active research hardware. Gains ship at zero and the arm gates refuse by design until identified values exist; a fresh checkout will not, and should not, move a motor.

---

## Building

Firmware is developed in **STM32CubeIDE** (dual-core project, configured for the H745 and run on the H755). Peripheral/pin configuration is managed through the `.ioc` (CubeMX); application code lives in the `USER CODE` regions and in the standalone driver/controller modules above.

The MATLAB toolchain (`matlab/`) runs the identification experiments, fits the plant, designs the gains, and hosts the live dashboard. The ESP32 console (`ESP32_Display/`, and `ESP32_Display_JointRx/` with the joint readout) is a PlatformIO/Arduino LVGL project; see [`ESP32_Display/FIRST_USE.md`](ESP32_Display/FIRST_USE.md) for its bring-up route. The joint node and the base receiver are PlatformIO projects on the same platform (pioarduino 53.03.13, Arduino-ESP32 3.1.3). `tools/joint_link_sim/run.sh` builds and runs the joint-path tests on a PC.

Each firmware module is self-contained and documented at the top of its source file; the shared inter-core contract is defined in [`Common/Inc/shared_state.h`](Common/Inc/shared_state.h).

---

## References

- **Eltohamy & Kuo (1997)**, *Real-time stabilisation of a triple link inverted pendulum using single control input*, IEE Proc. Control Theory Appl. 144(5): friction identification, position-heavy weighting, staged bring-up.
- **Kaheman, Fasel, Bramburger, Strom, Kutz & Brunton (2022)**, *The Experimental Multi-Arm Pendulum on a Cart: A Benchmark System for Chaos, Learning, and Control*, [arXiv:2205.06231](https://arxiv.org/abs/2205.06231): rates, safety layering, on-rig identification, and the acceleration-input approach.

---

*Built as a NERIC project. The architecture is intentionally boring where it counts; the interesting behavior lives in the physics, not in surprises from the firmware.*
