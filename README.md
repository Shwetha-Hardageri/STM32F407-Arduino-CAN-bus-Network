# P4: Two-node CAN bus network (STM32F407 + Arduino Uno)

A small in-vehicle-style CAN network built in 12 days (20 Nov to 1 Dec 2026). An **Arduino Uno** is the sensor node and an **STM32F407G-DISC1** is the dashboard node. They talk over CAN at **125 kbit/s** through two MCP2515 + TJA1050 modules.

What the project covers:

- a shared **message database** (IDs, lengths, cycle times, timeouts, scaling)
- periodic and command messages, with a slot schedule so the nodes do not transmit together
- **hardware acceptance filters** and masks
- **arbitration**, tested with a controlled collision (lower ID wins)
- **error handling**: error-active / error-passive / bus-off, bus-off recovery, node-loss detection
- **data integrity**: rolling counter and CRC-8 on the throttle frame
- a **UDS-style diagnostic service** (ReadDataByIdentifier, positive and negative responses)
- **logging and measurement**: machine-readable log, bus load, latency

**Status:** all required behaviours pass. See [Test results](#6-test-results). The temperature is simulated because the LM35 was never resolved (see [Known limits](#8-known-limits-and-open-items)).

---

## Photos and demo

| | |
|---|---|
| ![Full setup, top view](docs/setup_overview_1.jpeg) | ![Full setup](docs/setup_overview_2.jpeg) |
| Full setup: Uno, STM32, both CAN modules, keypad, breadboard | Same setup from another angle |
| ![STM32 dashboard node](docs/stm32_dashboard_node.jpeg) | ![CAN modules and wiring](docs/can_modules_wiring.jpeg) |
| STM32F407G-DISC1 dashboard node with its LEDs lit | The two MCP2515 CAN modules and the CANH/CANL wiring |

**Software output**

![STM32 SWV console in STM32CubeIDE](docs/stm32_swv_log.png)

STM32CubeIDE: the SWV console shows the frame log (`F,...` lines) and the 500 ms status line (`ERR-ACTIVE`, `TEC=0 REC=0`), with the debugger watching live values.

![Uno serial monitor](docs/uno_serial_monitor.png)

Arduino IDE: the Uno sketch and its serial status line (`100 ok`, `200 ok`, `555 sent`, `fail=0`, `TEC=0 REC=0`).

**Demo video:** 

https://github.com/user-attachments/assets/a9c1f64e-b135-4e93-a8ca-45a1d2906c10

 shows the LED and fan commands working over the CAN bus.

---

## 1. Hardware

| Part | Use |
|---|---|
| STM32F407G-DISC1 | Dashboard node: decodes frames, drives the 4 onboard LEDs, scans the keypad, sends commands |
| Arduino Uno | Sensor node: sends throttle (pot) and temperature, drives the fan and lamp LEDs |
| 2x MCP2515 + TJA1050 CAN module (8 MHz crystal) | CAN controller and transceiver, one per node |
| 4x4 matrix keypad | Commands on the STM32. The A to D column did not work on this unit, so keys 0 to 9, `*` and `#` are used |
| 10 kohm pot, 2 LEDs + 220 ohm resistors, 1 kohm resistors | Sensor input, outputs, level divider |

The project uses **no USB-UART adapter**. The DISC1 has no virtual COM port, so output goes through SWV/ITM and is saved to a text file (see [section 5](#5-logging-and-analysis)).

### Wiring

**CAN bus:** CANH to CANH, CANL to CANL, grounds joined, 120 ohm termination (module jumper) fitted at both ends. About 60 ohm between CANH and CANL with the power off.

> The two modules label CANH/CANL oppositely, so on this build the wires are **crossed**. Mark them so nobody "fixes" it.

**Uno + MCP2515**

| MCP2515 | Uno |
|---|---|
| VCC / GND | 5 V / GND |
| CS, SI, SO, SCK | D10, D11, D12, D13 |
| INT | D2 (wired, not used by the sketch) |

Other Uno pins:

| Pin | Function |
|---|---|
| A0 | Throttle pot (middle pin) |
| D4 | Fan LED (through 220 to 330 ohm) |
| D5 | Lamp LED (same) |
| D3 | Trigger output to the STM32 PD0 (arbitration and latency tests) |

**STM32 + MCP2515**

| MCP2515 | STM32 | Note |
|---|---|---|
| VCC / GND | 5 V / GND | Common ground with the Uno |
| SCK / SI / SO | PA5 / PA7 / PA6 (SPI1) | SO goes through a divider (two 1 kohm in series to GND, 1 kohm in series) because it swings to 5 V |
| CS | PB0 | GPIO output, label `MCP_CS`, idle high |
| INT | PB1 | EXTI1, falling edge, label `MCP_INT` |

Also: `PE3` (accelerometer chip select) must be held high because that chip shares SPI1. Keypad rows `PE7 to PE10`, columns `PE11 to PE14`. LEDs on `PD12 to PD15`.

**Test trigger wire (only for the arbitration and latency tests):** Uno `D3` through 1 kohm to STM32 `PD0`, with 2 kohm from PD0 to GND.

---

## 2. Software layout

```
P4. CAN bus network/
  README.md
  P4_CAN_node_stm32/              STM32CubeIDE project
    Core/Src, Core/Inc:
      mcp2515_stm32.c/.h   layer 1  CAN driver: SPI, registers, bit timing, filters, send/receive
      can_messages.h       layer 2  MESSAGE DATABASE (shared with the Uno)
      dashboard.c/.h       layer 3  application: decode, LEDs, keypad commands, status line
      can_diag.c/.h                 error flags, TEC/REC, node timeout, stale-frame abort, bus-off recovery
      day9.c/.h                     rolling-counter + CRC check, UDS-style diagnostic client
      arb_test.c/.h                 arbitration test responder, latency trigger edge
      logger.c/.h                   machine-readable log, latency measurement
      keypad.c/.h                   matrix scan with debounce
  arduino files/
    can_node_uno_day11/            FINAL Uno sketch (keep can_messages.h in the same folder)
    can_uno_day*/, can_node_uno_day6/, ...   earlier days (history)
  results/                         run1..run3 logs and CSVs, can_logger.py
  docs/                            photos, screenshots, demo video
```

| Layer | Responsibility |
|---|---|
| 3. Application | What each node does: display, LEDs, commands, error handling, tests |
| 2. Message database | IDs, DLCs, cycle times, timeouts, scaling, CRC-8, pack/unpack helpers |
| 1. CAN driver | MCP2515 registers and SPI only |

Rules: the driver knows no message IDs, the application uses only names from `can_messages.h` (never a bare `0x100`), and the database makes no hardware calls.

---

## 3. Message database

| ID | Direction | DLC | Cycle | Content |
|---|---|---|---|---|
| 0x100 | Uno to STM32 | 3 | 50 ms | B0 throttle 0..255 (0.392 %/bit), B1 rolling counter 0..255, B2 CRC-8 over B0..B1 |
| 0x200 | Uno to STM32 | 2 | 100 ms | Temperature, 0.1 C/bit, big-endian (250 = 25.0 C) |
| 0x300 | STM32 to Uno | 2 | 100 ms | B0 bit0 = fan, bit1 = lamp, B1 alive counter |
| 0x555 | Uno to bus | 1 | 100 ms | Filter test frame, accepted by nobody |
| 0x7DF | STM32 to Uno | 4 | on request | Diagnostic request `[03][22][DID hi][DID lo]` |
| 0x7E8 | Uno to STM32 | 4 to 8 | on request | Positive `[len][62][DID][data]` or negative `[03][7F][22][NRC]` |
| 0x7F0, 0x150, 0x250, 0x050 | | | | Arbitration test only: blocker, Uno contender, STM32 loser, STM32 winner |

**CRC-8:** SAE-J1850, polynomial 0x1D, init 0xFF, xor-out 0xFF (check value of "123456789" is 0x4B).

**Diagnostic DIDs:** 0x0100 temperature (0.1 C), 0x0101 throttle (raw), 0x0102 Uno uptime (s). Negative response codes: 0x11 service not supported, 0x13 wrong length, 0x31 request out of range.

**Timing rules**

- The Uno transmits only in slots after each received 0x300: +10 ms 0x100, +35 ms 0x200, +60 ms 0x100, +70 ms 0x555. So the nodes do not transmit at the same time in normal operation.
- The STM32 reports the sensor node missing if 0x100 is silent for 150 ms or 0x200 for 300 ms (3 x cycle).
- The Uno stops sending if no 0x300 arrives for 300 ms, and switches fan and lamp OFF after 500 ms (fail-safe).

**Hardware filters:** the STM32 accepts 0x100, 0x200 and 0x7E8. The Uno accepts 0x300, 0x7DF and the two STM32 arbitration IDs. Everything else is dropped in hardware (the frames are still acknowledged on the bus).

---

## 4. Build and use

### Uno
1. Install the **autowp mcp2515** library (header `mcp2515.h`). If the IDE cannot find it, check that the libraries path has no non-ASCII characters.
2. Open `arduino files/can_node_uno_day11/can_node_uno_day11.ino` with `can_messages.h` next to it. Board: Arduino Uno. Upload.
3. Serial Monitor at 115200.

Options at the top of the sketch: `UNO_FILTERS`, `UNO_SYNC_TO_CMD`, `UNO_SEND_NOISE`, `SIMULATE_TEMP`, `UNO_ARB_TEST`.

### STM32 (STM32CubeIDE)
- Clock: HSI, PLL M=8, N=50, P=4, giving **25 MHz** SYSCLK.
- SPI1: master, 8 bit, MSB first, CPOL low, CPHA 1 edge, software NSS, prescaler 128 at start-up. Arbitration mode raises it to /16.
- `PB0` `MCP_CS` output high, `PE3` `ACCEL_CS` output high, `PB1` `MCP_INT` EXTI1 falling edge with the interrupt enabled in the NVIC.
- `main.c` calls `dashboard_init()`, `log_init()` once, then `dashboard_task()` and `log_task()` in the main loop.
- Output: Debug configuration, enable **Serial Wire Viewer** with the **core clock set to 25 MHz**, open *SWV ITM Data Console*, enable port 0, Start Trace, Resume.

Start order: power both boards, Uno first.

### STM32 keypad
| Key | Action |
|---|---|
| 1 / 2 | Fan ON / OFF |
| 3 / 4 | Lamp ON / OFF |
| 0 | Everything OFF |
| 5 | Send one 0x555 test frame (filters must drop it) |
| 6 | Arbitration mode on / off |
| 7 | Switch the STM32 arbitration ID between 0x050 (wins) and 0x250 (loses) |
| 8 | Dump error flags and counters |
| 9 | Force a hard controller re-init |
| `*` | Send the next diagnostic request (temperature, throttle, uptime, unknown DID, repeating) |
| `#` | Print the integrity and diagnostic counters |

### STM32 LEDs
| LED | Meaning |
|---|---|
| Green | Throttle and temperature frames arriving on time |
| Orange | Temperature at or above 27.0 C (clears at 26.0 C or below) |
| Red | A message has timed out (sensor node missing) |
| Blue | Throttle above 50 % |

### Uno serial commands (115200)
| Key | Action |
|---|---|
| `a` / `r` | One arbitration collision / 20 collisions with a summary |
| `b` | Toggle 125 / 50 kbit/s (baud mismatch test) |
| `e` | Dump flags and bus-off / watchdog counters |
| `x` / `X` | Corrupt the next 1 / 3 throttle frames after the CRC is computed |
| `m` / `M` | Drop the next 1 / 3 throttle frames |
| `l` / `L` | Latency test: one throttle step + D3 pulse / give the throttle back to the pot |

### Status line (STM32, twice a second)
`[ms] THR % TEMP C | state EFLG node | FAN LAMP | rx other irq pin canintf miss tx ntx busy txc TEC REC`

`rx` frames accepted, `irq` interrupts (equals `rx` in normal operation), `other` unexpected IDs, `miss` lost throttle frames (from the rolling counter), `tx` commands sent, `busy` TX buffer still busy, `txc` TX buffer flags (bit 5 = lost arbitration), `TEC`/`REC` error counters.

---

## 5. Logging and analysis

The STM32 writes one ASCII line per event. With `LOG_TO_ITM 1` the lines go to the SWV console, which you save as a text file:

```
F,<t_ms>,<R|T>,<id hex>,<dlc>,<data hex>     frame received (R) or sent (T)
L,<seq>,<dec_us>,<led_us>                     latency of one throttle step
#DROP,<n>                                     log buffer overflow
```

Analyse a saved capture (no hardware needed):

```
pip install pyserial
python can_logger.py --file run1.txt --out run1
```

Outputs `<out>_frames.csv` (decoded frames), `<out>_busload.csv` (per second), `<out>_latency.csv`, plus a summary. The script writes these into the folder where you run it.

Bus load = bits per second / 125000. Nominal frame bits `47 + 8*DLC`, worst case adds `floor((34 + 8*DLC - 1) / 4)` stuff bits. For a true bus load the STM32 must see every ID, so set `DASH_FILTERS 0` (this is the current value in `dashboard.h`). **Set `DASH_FILTERS 1` for normal use.**

---

## 6. Test results

Captures are in `results/`. Code version: add your git commit hash here.

| # | Test | Expected | Actual | Result |
|---|---|---|---|---|
| 1 | Normal operation (60 s) | 0x100 every 50 ms, 0x200 every 100 ms, no CRC errors | 0x100: 40 / 50.0 / 60 ms (20.0/s). 0x200: 90 / 100.0 / 110 ms (10.0/s). 1220 throttle frames, 0 CRC errors (run 1) | Pass |
| 2 | Bus load | Under 5 % at 125 kbit/s | 2.08 % nominal, 2.48 % worst case, all IDs incl. 0x555 (run 2). Adding the STM32's own 0x300 by calculation: about 2.58 % / 3.08 % | Pass |
| 3 | Node loss (CANH unplugged) | Error-passive, node-missing flag, recovery, no bus-off | ERR-ACTIVE to ERR-PASSIVE (TEC = 128) at 9250 ms. SENSOR NODE MISSING at 9350 ms. Stale TX frames aborted every 300 ms. Frames resumed at 10740 ms, "BACK after 1450 ms". Back to ERR-ACTIVE, no bus-off | Pass |
| 4 | Corrupted frame (`x`, `X`) | Bad CRC detected, frame discarded, no wrong value shown | `x`: crc_err = 1, missed = 0. `X`: crc_err = 3, missed = 0, brief node-missing (50 ms) | Pass |
| 5 | Missing frame (`m`, `M`) | Rolling-counter gap detected | `m`: missed = 1. `M`: missed = 3, brief node-missing (50 ms) | Pass |
| 6 | Simultaneous transmit | Lower ID wins every time | STM32 0x050 vs Uno 0x150: STM32 won 20/20, wrong_winner = 0, MLOA = 0. STM32 0x250: Uno won 20/20, wrong_winner = 0, MLOA = 1 on 20/20. TEC = REC = 0 | Pass |
| 7 | Bus-off recovery | TXBO set, TX stopped, automatic recovery | Uno: `busoff = 3 recovered = 3 hard = 0`, healthy afterwards. STM32: five bus-off / recovery cycles between 24350 and 33900 ms, each recovered within one 50 ms poll | Pass |
| 8 | Diagnostic request | Response matches the broadcast value | 24.4 C = 24.4 C, throttle 89.4 % (raw 228), uptime 366 s. Round trip 2 to 3 ms | Pass |
| 9 | Unknown DID 0x0999 | Negative response | NRC 0x31 (requestOutOfRange) | Pass |
| 10 | Diagnostic timeout (Uno unplugged, `*`) | TIMEOUT after about 100 ms | `DIAG: TIMEOUT, no response to DID 0x0100 within 100 ms`, timeout = 1 | Pass |
| 11 | Latency (22 steps, 0 timeouts) | Decoded within a few ms | Edge to decoded 0.8 ms. Edge to LED written 1.8 / 8.1 / 21.1 ms (min / mean / max) | Pass |
| 12 | Hardware filters | Filtered ID never reaches the node | `other = 0` on both nodes while 0x555 and STM32 test frames were sent | Pass |

**Notes**

- **Test 3:** an unacknowledged transmission pushes a node to error-passive (TEC 128) but not to bus-off. Bus-off needs bit errors (short circuit or baud mismatch), which is why test 7 uses a separate fault.
- **Test 7:** TEC reads 0 while bus-off, so bus-off is detected from the EFLG `TXBO` bit, not from TEC. The hardware recovers after 128 x 11 recessive bits (about 11 ms at 125 kbit/s), so 50 ms is only the polling interval. The Uno once counted 37 bus-off events in a single fault session.
- **Test 8 (diagnostics):** a request while the Uno was unplugged did not block the TX buffer, because the stale-frame abort frees it.
- **Test 11:** the 0.8 ms is for an event-triggered frame sent at the step. A value waiting for its periodic slot adds up to about 50 ms, so worst case is about 70 ms (50 ms cycle + 21 ms). The extra 1 to 20 ms on the LED comes from the STM32 main loop, not from CAN.
- **Corrupted frames, baud mismatch:** the display shows `---`, never a wrong value. TEC climbed to 247 and then fell by 5 per 0.5 s (one per acknowledged command), returning to ERR-ACTIVE after about 12 s with no reset.

---

## 7. Latency and bus load summary

| Run | Condition | Frames | Nominal load | Worst case |
|---|---|---|---|---|
| 1 | Filters on (lower bound) | 1830 in 61 s | 1.64 % | 1.96 % |
| 2 | All IDs | 2022 in 50.5 s | **2.08 %** | **2.48 %** |
| 3 | Latency run | 1384 in 45 s | 1.67 % | 1.99 % |

Use run 2 as the honest bus-load figure. In run 3 the 0x100 minimum period of 2 ms is expected: each latency step sends one extra frame right after the D3 pulse.

---

## 8. Known limits and open items

1. **Bit rate is 125 kbit/s.** 250 and 500 kbit/s were not reliable on these breadboard modules (lost-arbitration flag, high REC in a lone-node test), so bus load is calculated against 125 kbit/s.
2. **Temperature is simulated** (20.0 to 29.9 C ramp, `SIMULATE_TEMP 1`). The LM35 stayed near 530 mV and was not resolved.
3. **Day 6 collision failure is unexplained.** With the Uno transmitting freely and the STM32 sending commands, the bus went into repeated errors, also at 50 kbit/s. The controlled arbitration test shows the modules do arbitrate correctly. The slot schedule avoids the situation and is kept as a design decision.
4. **Keypad:** the A to D column did not work, so diagnostics use `*` and `#`.
5. **Loose breadboard wires** on the SPI side caused intermittent stalls earlier. The Uno has an RX watchdog (logs `RX QUIET`, re-inits after 1.5 s). During arbitration tests the bus is silent on purpose, so the watchdog counters rise then; this is not a fault.
6. **Uno status line is long** (about 170 characters, roughly 10 ms of blocking), which reduces the margin of the slot schedule. Print it less often if timing gets tight.
7. **Not measured:** the 25 % bus-load stress test (skipped, optional), the hard-recovery counter on the STM32, and the cause of one 12.65 s "sensor node missing" period that happened while a fault was injected.

### Lessons learned
- MISO needs a divider (the MCP2515 SO pin swings to 5 V) and the INT pin gets a series resistor.
- Print each Uno status line with a single call, because half-built lines get scrambled by the serial monitor.
- Bus-off and error-passive are different states, and they are triggered by different faults.

---

## 9. Progress log

| Day | Done |
|---|---|
| 1 | Uno + MCP2515: SPI, 8 MHz timing, loopback test |
| 2 | STM32 + MCP2515 driver (reset, registers, bit timing, send/receive), loopback, 5 V to 3.3 V divider on MISO |
| 3 | First real frame Uno to STM32 with acknowledge, bit rate set to 125 kbit/s, CANH/CANL crossing found |
| 4 | Sensor node: pot, simulated temperature, message table, timer-driven transmit |
| 5 | Dashboard: interrupt receive on INT, decode, SWV output, LEDs, keypad with debounce |
| 6 | Commands 0x300 from the keypad, Uno LEDs and fail-safe, slot schedule |
| 7 | Hardware filters and masks, controlled arbitration test (lower ID wins) |
| 8 | Error handling: bus state machine, bus-off recovery, stale-frame abort, node-missing detection |
| 9 | Rolling counter + CRC, fault injection, UDS-style diagnostics |
| 10 | Logging, bus load, latency measurement |
| 11 | Code split into driver, message database and application, test report |
| 12 | Documentation, photos, demo video |
