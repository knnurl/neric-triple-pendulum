# Base receiver: joints 2 and 3 to the STM32

Firmware for a second **ESP32-C3 Super Mini** (MAC A8:46:74:DD:EC:08, the first node board),
mounted beside the Nucleo on
the fixed base at the motor end. (The folder name is from when it was planned
on the cart.) It hears the link 2 node's ESP-NOW broadcast
([../ESP32C3_JointNode](../ESP32C3_JointNode)) and forwards every packet to the
STM32 over a one-way UART. That makes it the joints' path to the controller.
The display hears the same broadcast and only shows it.

Why a separate board: the display ESP32 also drives an 800×480 screen, its
UI and touch. A crash, a brown-out or a reflash for a UI change would cut the
joint data and stop the run. This board does one job. It also gives the
joints a clean UART, at a steadier delay, than the display's soldered
console link.

## How it works

- **Receive.** `src/joint_rx.cpp` and `joint_rx.h` are **byte-identical** with
  `ESP32_Display_JointRx/src/`: keep them that way. The radio callback checks
  each packet, accepts only the node in `JOINT_NODE_MAC`, drops duplicates
  and late copies, notices node restarts, and keeps link statistics.
- **Forward.** A task sends each packet as esp_link frame 0x30
  (`JrForward_t`, with `fwd_us` and the RSSI) through `src/uart_link.cpp`. The
  build sets `JOINT_FORWARD_TO_STM32=1` in `platformio.ini`; without it the
  firmware refuses to compile.
- **Line.** `JR_CART_UART_BAUD`, 2 Mbaud, 8N1, transmit only. A frame takes
  215 us on the wire (467 us at the display link's 921 600). The baud rate is
  exact on both ends.

## Wiring

| Super Mini | Nucleo-H755ZI-Q | |
|---|---|---|
| **GPIO21** (pad "21"; D6 on a XIAO) | **PC7**, USART6_RX: CN7 pin 11 (D21), also CN12 pin 19 | data, one way |
| GND | GND | |
| 5V | 5V | power, about 100 mA |

- **Pin check.** PC7 is CN7 pin 11 (D21) per ST UM2408 Rev 6, Table 17.
  Every header position: page 2 of
  [../docs/STM32_pinout.pdf](../docs/STM32_pinout.pdf).
- **Short wire.** Keep the wire short (the board sits beside the Nucleo).
  2 Mbaud over a few centimetres is fine.
- **USB and 5 V.** Unplug the 5 V wire before plugging the board's USB in, so
  the two supplies never meet. The ground-loop rule applies too: no PC on its
  USB while the motor is armed.
- **Antenna.** Chip antenna on the board: keep it clear of the profiles and
  the motor wiring.

## Build and flash

```
cd ESP32C3_CartReceiver
pio run -t upload
pio device monitor
```

## Status line (USB serial, once a second)

The same `jr ...` line as the display's receiver:

| Field | Meaning |
|---|---|
| packets per second | received |
| lost (samples) | lost packets, and samples not recovered from the repeats |
| gap max | longest gap between packets |
| outages | gaps of 10 ms or more |
| spread | delivery jitter |
| rssi | signal strength |
| foreign | packets from other nodes |
| fwd drops | forward queue full |

"waiting for the joint node" means nothing has arrived yet: check the node
is powered, and that `JR_CHANNEL` and `JOINT_NODE_MAC` match it.

## On the STM32

The M4's `CM4/Core/Src/joint_uart.c` sets up USART6 by hand, receive only on
PC7, with DMA1 Stream 2; CubeMX doesn't know about it. `joint_uart_rx.c`
parses the stream and stamps every frame's end on the shared clock.
`joint_link.c` turns frames into timed samples for the M7 (`joint_est.c`).
Unit-tested in `tools/joint_link_sim` (`m4_joint_uart_test`).

At each boot the ESP32-C3's ROM prints its boot text on GPIO21 at 115 200 baud.
The STM32 sees framing errors and restarts its reception; that's expected.

## Status

Builds (RAM 10.7 %, flash 70.6 %). **Not yet run on a board.** The receive
code is the display's, already exercised in the simulation.
