# Bring-up, start to finish

The order to bring the rig up in, from flashing to the first triple balance.
Each step says what to do, what "pass" looks like, and what it needs first.
It keeps the U-numbers of the earlier bench plan; the radio-joint steps are
R1 to R3. Details: [JOINTS_RADIO.md](JOINTS_RADIO.md), the board READMEs, and
`ESP32_Display_JointRx/FIRST_USE.md`.

Boards, links and pins at a glance: [simple diagram](img/system_simple.svg),
[detailed diagram](img/system_detailed.svg); for printing,
[simple PDF](system_simple.pdf) and [detailed PDF](system_detailed.pdf).

## Rules for every step

- **Never arm or power the motor with the Nucleo's ST-Link USB plugged in.**
  The ground loop dropped the board off USB and Ethernet on 2026-12-11. For
  motor work, power the Nucleo from 5V_EXT with the USB out: JP2 jumper on EXT
  (pins 5-6), 5 V (4.75 to 5.25 V, 500 mA max) into CN11 pin 6, GND on CN11
  pin 8. Older Nucleo-144 manuals call this input E5V; on this board JP1 is
  the ST-LINK reset jumper. Header positions: page 2 of
  [STM32_pinout.pdf](STM32_pinout.pdf).
- **No PC on any ESP32's USB while the motor is armed**, for the same
  reason. Unplug the base receiver's 5 V wire before plugging its USB in.
- **Supply:** about 45 V with a current limit (3 A for bench work). Swap to
  the 500 W unit before swing-up.
- **Stopping:** Esc or F9 in the panel (F9 works even when MATLAB isn't
  focused), the panel's Idle button, the Nucleo button.
- **Before any torque experiment:** end stops with springs fitted, and end
  switches wired.

## 1. Flash (U1)

| Board | Project | How |
|---|---|---|
| STM32 M7 **and** M4, together | `CM7`, `CM4` | CubeIDE build, then STM32_Programmer_CLI. Both cores: the shared memory and the telemetry grew on 2026-12-12. |
| Link 2 node | `ESP32C3_JointNode` | `pio run -t upload` (done 2026-12-15, MAC 3C:DC:75:3B:82:18) |
| Base receiver | `ESP32C3_CartReceiver` | `pio run -t upload` |
| Display | `ESP32_Display_JointRx` | `pio run -t upload`, through the "USB" port |

STM32, from the repo root in PowerShell, with the motor unpowered (the
ST-Link USB is in). M7 first, then M4, then reset. Not yet run on this board
[Verify]:

```powershell
$cli = "C:\Program Files\STMicroelectronics\STM32Cube\STM32CubeProgrammer\bin\STM32_Programmer_CLI.exe"
& $cli -c port=SWD mode=UR -w CM7\Debug\STM32H745_Nucleo_M4_ETH_CM7.elf -v
& $cli -c port=SWD mode=UR -w CM4\Debug\STM32H745_Nucleo_M4_ETH_CM4.elf -v -rst
```

ESP32s: unplug the base receiver's 5V wire from the Nucleo before its USB
goes in.

**Pass.** Run the panel against the real board:
- Link chip green, about 100 pk/s;
- M7 loop chip at 5000 Hz;
- the Radio chip reads "off" until the receiver is wired.

**Tip.** Open an ESP32's USB serial with DTR and RTS off (PlatformIO's
monitor does). Opening it with pyserial's defaults resets the C3 into
download mode.

## 2. ODrive watchdog drill (U2)

The ODrive settings are already saved over CAN (2026-12-11). The drill is
left:
1. Nucleo on 5V_EXT (JP2 on EXT), USB out.
2. Arm in POT velocity 0.
3. Unplug CAN, or halt the M7.

**Pass:** the axis disarms with `WATCHDOG_TIMER_EXPIRED` within about 0.5 s.
Recover with Clear errors.

## 3. Link 1 encoder (U1)

Fix the magnet. On 2026-12-11 it read MAGL with AGC 255: field too weak,
gap too big or magnet missing.

**Pass:** Encoder chip green, AGC 40 to 180, MAGL clear.

**The cable.** The Nucleo is fixed at the motor end, so joint 1's encoder
(SPI1 at 1.5625 MHz: SCK, MISO, MOSI, CS, 3V3, GND) runs up to about 1.5 m
in a cable that moves with the cart. Twist each signal with a ground, or use
shielded cable, and keep it in the cable carrier. Then move the cart end to
end by hand and watch the encoder error counts (parity, EF, dead) in the
panel: they must stay at 0. If they climb, lower the SPI1 clock further
(prescaler 64 now; 6.25 MHz gave about 3% rejects on this cable).

## 4. Rail ends (U9)

1. Print the P2S plate: stops, switch brackets, trip vane. Fit 4 springs
   (about 7 N/mm, OD ≤ 10 mm, 50 mm).
2. Wire the switches normally-closed to GND:
   - home-end hard limit to PD15;
   - far-end hard limit to PE11;
   - inboard homing switch to PE13.

   Then `RAIL_HOME_SWITCH_WIRED` 1.

**Pass:**
- Home rail creeps onto PE13 and zeroes there;
- pressing each end switch cuts power and latches (Rail chip "end switch",
  then Clear errors).

## 5. Estimator (U3)

1. Home, let link 1 hang still, press Zero θ (hanging). Upright stays
   θ = 0: the firmware takes it 180° from the hanging reading, so θ now
   reads ±180°. (The ESP32 display's ZERO button still expects link 1
   held upright.)
2. Swing link 1's free end towards the far end: θ must read positive
   (about +170° from hanging). If not, use Flip sign in the panel, then set
   `STATE_EST_THETA_SIGN`.
3. Record a free swing: `id_logger('free')`.

**Pass:** clean θ and θ̇, no ring drops.

## 6. Measurements (U4)

- **`pulley_circ`:** jog, read Δrev, tape-measure. Nominal 0.072 m/rev.
- **`RAIL_TRAVEL_REV`:** about 16.1 rev between the soft switches. Set it
  in `rail_limits.h` and in `CART_DISP_MAX_REV` in both display copies'
  `ui.cpp`.

## 7. Display console (U10, revised 2026-12-12)

1. Flash and check first light. The driver now sets up the CH422G and uses
   the schematic's pins. If the screen stays dark, prove the board with
   Waveshare's demo (FIRST_USE.md).
2. Wire the console:
   - solder a wire on R97 (CH343 side) to PD6;
   - PD5 through 1 kΩ to J6 pin 3 (GPIO6);
   - J6 pin 2 to GND.

**Pass:**
- LINK dot green, mode pill follows the panel;
- HOME, ZERO, CLEAR and the mode buttons act;
- numbers show (not "f");
- the EXPERT page's joints block reads "waiting for the joint node".

## R1. Radio joints on the bench

The node runs on its battery, where link 2 will be. The base receiver is on
USB only (not yet on the STM32), and so is the display.

1. Turn each encoder magnet by hand. Watch the angles on the display's
   EXPERT page and in the receiver's `jr` line.
2. Log the receiver's USB serial for an hour: `pio device monitor > joints_1h.log`.
3. Measure the node's current. Optionally add the battery divider (node
   README).

**Pass:**
- "lost (samples)" stays 0;
- outages stay 0;
- RSSI is steady;
- the node's own line shows "air" at about 370 µs and send errors 0.

## R2. Radio joints into the STM32

Wire the base receiver:
- D6 to PC7: CN7 pin 11 (D21);
- 5V to CN8 pin 9;
- GND to CN8 pin 11.

**Pass:**
- the panel's Radio chip is green, "1000/s · −xx dBm";
- with "Links wired" 3, the rig view moves when you turn the magnets;
- the display shows the same angles.

## 8 to 10. Single-link system ID and first balance (U5 to U7)

1. Run free swings, steps, a chirp, and PRBS (held out), smallest
   amplitudes first.
2. Run `id_fit` (aim for 80 % or better), then `lqr_design`. Paste
   `BAL_K_BASE` and rebuild.
3. First balance.
4. Abort drills: button, E-STOP, push past 15°, soft-band exit, and the
   three fault drills.

The radio joints aren't needed for this.

## Parallel: mechanics

- **Rail 2.** Single-rail dial-gauge test, then decide on the roller outrigger.
- **Motor upright.** USB-C notch.
- **Table height.** Confirm it before cutting the 300 mm links.
- **Links v1.**
  - Waterjet the plates, CNC the H7 bores, bond the bearings.
  - Joint 2's magnet rod and cap: centre it by watching the MAG register
    over a turn.
  - Fit the AS5047P boards.
  - Node, cell and switch in the link 2 tray, antenna clear.

## R3. Radio joints on the rig

1. **Signs.** Hold link 1 still and tip link 2 towards the far end: joint 2
   must read positive. Same for link 3. Otherwise set `JOINT_EST_SIGN_2/3`
   to −1.
2. **Zero.** Let the whole chain hang straight and still, and press Zero θ
   (hanging). That zeroes link 1 (upright = 180° from here) and joints 2
   and 3 (straight hanging is the same as straight up for them).
3. **Radio latency.** Mount a radio encoder's magnet on the same turning
   shaft as the wired joint 1 encoder. Log both, fit the time offset between
   them, and set `JOINT_RADIO_LATENCY_US` (300 µs estimate now).

## 11. Triple balance

1. System ID of the triple, then the LQR design.
2. Set `CTRL_USES_JOINTS_23` 1. Arming then needs valid, zeroed joints, and
   radio loss ends the run with a controlled cart stop.
3. Retune `JOINT_EST_KF_Q` with the gains.
4. Abort drills plus a **radio-loss drill:** switch the node off mid-run.
   **Pass:** the run stops within about 10 ms and the cart brakes to a halt.
5. Consider `CART_BRAKE_ON_ABORT` for fast runs.

## 12. Swing-up (U8)

Only after balance is boringly reliable, and on the 500 W supply.

## Merging

Once steps 1 to 7 and R1 to R2 pass on the rig, merge `odrive-sdo-bridge`
into `main`.
