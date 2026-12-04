# Capstone UWB — Heads-Up Display ranging firmware

Auburn ELEC senior capstone, Fall 2026. An operator wears a vest carrying several Qorvo
DWM3000 UWB radios. One ESP32 on the vest switches between them over SPI, and each radio
runs **double-sided two-way ranging (DS-TWR)** with a single beacon worn by the tracked
person. Trilateration uses the per-radio distances to locate the beacon relative to the
wearer (target: ≤ 1 m error).

This is a fork of the CircuitDigest
[ESP32-DWM3000-UWB-Indoor-RTLS-Tracker](https://circuitdigest.com/microcontrollers-projects/diy-indoor-uwb-positioning-system-using-esp32-and-qorvo-dwm3000).
Upstream had one tag radio ranging with three fixed anchors. This project turns that around:
**several radios on one ESP32 range to one moving beacon.**

---

## 1. Roles and names

The written reports and the code used opposite words. The code now uses **vest** and **beacon**.

| Unit | This code | Reports / slides | Older code | Hardware | DS-TWR role |
|---|---|---|---|---|---|
| Operator's vest: 1 ESP32 + 3 DWM3000 | **vest**, env `vest`, `src/Vest` | "anchor unit"; each radio is an "anchor" | `tag`, `src/Tag`, `AnchorData anchors[]` | ESP32 DevKit V1 + DWM3000EVB × N | **Initiator** (sends Poll and Final) |
| Tracked person: 1 ESP32 + 1 DWM3000 | **beacon**, env `beacon`, `src/Beacon` | "tag" / "beacon" | `anchor`, `src/Anchor` | ESP32 DevKit V1 + DWM3000EVB | **Responder** (sends Response and Report) |

Inside the vest firmware, **R0, R1, …** are the vest's own radios (index *k* in the radio table).

```
VEST (operator), env "vest"                          BEACON (tracked person), env "beacon"
ESP32 ── shared SPI (SCK 18, MISO 19, MOSI 23)       ESP32 ── DWM3000  CS 4, RST 27, ID 1
  ├─ R0  DWM3000  CS 4  RST 27  ID 10  ─┐
  ├─ R1  DWM3000  CS 5  RST 26  ID 11  ─┼─ DS-TWR, one vest radio at a time ─►
  └─ R2  DWM3000  CS 15 RST 25  ID 12  ─┘
  │
  └─ Wi-Fi access point "PIPBOY-RADAR" ──UDP──► PIP-RADAR display (Cheap Yellow Display ESP32)
```

---

## 2. Hardware and wiring

### Pin table

| Signal | Vest R0 | Vest R1 | Vest R2 | Beacon |
|---|---|---|---|---|
| SCK | GPIO 18 (shared) | GPIO 18 (shared) | GPIO 18 (shared) | GPIO 18 |
| MISO | GPIO 19 (shared) | GPIO 19 (shared) | GPIO 19 (shared) | GPIO 19 |
| MOSI | GPIO 23 (shared) | GPIO 23 (shared) | GPIO 23 (shared) | GPIO 23 |
| CS (active low) | **GPIO 4** | **GPIO 5** | **GPIO 15** | GPIO 4 |
| RSTn | **GPIO 27** | **GPIO 26** | **GPIO 25** | GPIO 27 |
| IRQ | not used (firmware polls status) | not used | not used | not used |
| 3V3 / GND | 3.3 V buck regulator | 3.3 V buck regulator | 3.3 V buck regulator | 3.3 V |
| Over-the-air ID | 10 | 11 | 12 | 1 |

### Wiring rules

- **SCK, MISO and MOSI are shared.** Every radio needs its **own CS** and its **own RSTn**.
  A shared RST line would wipe every radio's configuration whenever one is reset. Bus test
  **D** checks that they are separate.
- Every CS is driven **high (deselected) before any SPI traffic**, so two radios never drive MISO at once.
- **RSTn is never driven high.** The firmware pulls it low for 10 ms and then releases it (input).
- **Power:** the DWM3000 is 3.3 V only. The ESP32's 3.3 V pin cannot supply the radios; use the
  dedicated 3.3 V buck regulator (1.8 A). Every harness needs a solid **GND** as well as 3V3.
  A radio whose DEV_ID reads as `0x00000000` is not answering at all: no power, or its CS or
  ground is open. A radio whose SPI reads are clean while idle but corrupt while receiving
  (bus test **I**) has a power or ground problem on its own harness or board.
- GPIO 5 and GPIO 15 are ESP32 **strapping pins**. They work as idle-high CS lines, but
  suspect them if the ESP32 will not boot with radios attached. Avoid GPIO 12.

### Adding a radio

Add one line to the radio table in **`include/vest_radios.h`**:

```cpp
static const VestRadioConfig VEST_RADIOS[] = {
//    CS  RST  TX ant.   x_in   y_in   z_in
    {  4, 27, 16350,   -8.0f,  0.0f,  0.0f },   // R0 -> over-the-air ID 10
    {  5, 26, 16350,    8.0f,  0.0f,  0.0f },   // R1 -> over-the-air ID 11
    { 15, 25, 16350,    0.0f,  4.0f, 10.0f },   // R2 -> over-the-air ID 12
};
```

The vest and the bus test both read this table. The radio count, the radio's ID (10 + k),
bring-up, switching and output all follow from it. The beacon already answers IDs 10 to 17
(`MAX_VEST_RADIOS` = 8 in `include/uwb_config.h`).

`x_in`, `y_in`, `z_in` are the radio's antenna position in inches in the **vest frame**, used
for trilateration (§4). Measure each antenna centre as straight lines from one origin point on
the vest (0, 0, 0):

| Axis | Direction | + is |
|---|---|---|
| x | left / right | toward the **wearer's right** |
| y | depth | **forward** (the way the wearer faces) |
| z | height | **up** |

The values above are **placeholders** (two side radios and a chest radio). Enter the measured
values and set `RADIO_POSITIONS_ARE_PLACEHOLDERS` to `false` in the same file.

---

## 3. Build and flash

PlatformIO (installed through VS Code). If `pio` is not on PATH, use
`%USERPROFILE%\.platformio\penv\Scripts\pio.exe`.

| Env | Flash to | What it is |
|---|---|---|
| `vest` | vest ESP32 | Multi-radio DS-TWR initiator |
| `beacon` | beacon ESP32 | Single-radio DS-TWR responder |
| `vest_bustest` | vest ESP32 | SPI-bus and RF self-test; sends no ranging traffic (§6) |

```
pio run                                           # build all three
pio run -e vest   -t upload --upload-port COM3
pio run -e beacon -t upload --upload-port COM5
pio device monitor -b 115200 -p COM3
```

The COM ports are examples; check yours in Device Manager. To save a log, use
`py_script/serial_logger.py` (set `PORT` for each board). Opening a serial port can toggle
DTR/RTS and reset the ESP32, so a boot banner at the start of a log is normal.

Shared over-the-air settings (IDs, frame types) live in **`include/uwb_config.h`**, which
both firmwares include. The radio settings (channel 5, preamble 128, code 9, PAC 8, 6.8 Mb/s)
live in the driver and **must match on both ends**.

---

## 4. Protocol

### Frame layout

Custom frames with no IEEE 802.15.4 MAC header; frame filtering is off. The radio appends a 2-byte FCS.

| Byte | Field | Values |
|---|---|---|
| 0 | mode | 1 = ranging, 7 = error frame |
| 1 | sender ID | vest radio *k*: 10 + *k*; beacon: 1 |
| 2 | destination ID | |
| 3 | frame type | 1 Poll, 2 Response, 3 Final, 4 Report (`enum FrameType`) |
| 4–7 | `t_roundB` (Report only) | int32 little-endian, DW time units |
| 8–11 | `t_replyB` (Report only) | int32 little-endian, DW time units |

One DW time unit ≈ **15.65 ps** (1 / (128 × 499.2 MHz)).

### One exchange

```
vest radio k (ID 10+k)                       beacon (ID 1)
T1  Poll     (type 1, dest 1)  ──────────▶  T2
T4           ◀──────────  Response (2, dest 10+k)  T3
T5  Final    (type 3, dest 1)  ──────────▶  T6
             ◀──────────  Report   (4, dest 10+k)  [t_roundB, t_replyB]

Vest:   Ra = t_roundA = T4 − T1      Da = t_replyA = T5 − T4
Beacon: Rb = t_roundB = T6 − T3      Db = t_replyB = T3 − T2
```

- The beacon answers **whichever radio sent the Poll** and accepts the Final only from that radio.
  A new Poll from any vest radio abandons a session in progress.
- The vest accepts a Response or Report only if the sender is 1, the destination is its active
  radio's ID, and the frame type is the expected one. Anything else is counted as `ignored`
  and the receiver is re-armed.
- All four vest timestamps come from **one radio's clock**, so radios are switched only
  **between** exchanges: after every exchange, successful or failed.
- Nothing is printed between T2 and T3 (beacon) or between T4 and T5 (vest). Printing there
  stretches the reply time and adds clock-drift error.
- One exchange takes about 8 ms, so each radio measures about 36 times a second with three
  radios (about 60 with two).

### Distance

`computeTofTicks()` uses symmetric DS-TWR with a clock-offset correction:

```
ToF = [ (Ra − Db) + (Rb − Da) − (Da − Db)·(1 − c) ] / 4      c = 1 ± measured clock offset
distance_cm = ToF × 15.65 ps × speed of light
```

The vest keeps a **30-sample median** per radio (under 1 s of data with three radios) and
prints it. Qorvo's reference uses the asymmetric form `(Ra·Rb − Da·Db) / (Ra + Rb + Da + Db)`;
switching to it may improve accuracy.

### Trilateration (beacon location)

Every 250 ms the vest turns the radios' median distances into the beacon's position
(`src/Vest/trilateration.*`). It uses every radio that is online and has a valid distance
less than 1 s old; it needs at least 3, and their positions must not lie in one line.

- **Frame:** the vest frame of `include/vest_radios.h` (§2): x right, y forward, z up, inches,
  from the vest origin.
- **Method, 3 radios** (any 3 points lie in one plane, usually a tilted one on the vest):
  subtracting radio 0's sphere equation from the others gives a linear system that fixes the
  beacon's position within the radios' plane exactly, and then its distance from the plane.
  It does **not** fix which side of the plane the beacon is on: the two mirror points give
  identical distances. The firmware takes the side toward `BEACON_SIDE_*` in
  `include/vest_radios.h` (forward, +y). A beacon behind the wearer is shown mirrored in front.
- **Method, 4+ radios not in one plane:** the same subtraction gives a 3D linear system
  (least squares), with no mirror ambiguity.
- **Boot check:** `[TRILAT] WARNING: …` if the radios are in a line, or if their plane nearly
  contains the forward direction (for example all three at the same height), because then
  front and back cannot be told apart.
- **`fit error`:** RMS difference between each radio's distance to the computed point and its
  measured distance. With exactly 3 radios the three distances can almost always be met
  exactly (3 unknowns), so it stays near 0 and only rises when no point fits them (the
  distances are impossible together). With 4+ radios it shows how much the distances disagree
  (calibration offsets, multipath).
- **Accuracy:** with radios a baseline *B* apart and the beacon *D* away, one radio's range
  error moves `x`/`y` by about error × *D* / *B*. For example, hips 14 in apart and the beacon
  10 m away amplify 1 in of range error to about 28 in. Per-radio calibration (§7) matters
  far more for the location than for the distances.
- A self-test with known answers runs at boot (`[TRILAT] self-test passed`).

### Display link (Wi-Fi)

The vest hosts a Wi-Fi access point and streams each fix to the **PIP-RADAR** display
(an ESP32-2432S028 "Cheap Yellow Display"; separate PlatformIO project, not in this repo).
Code: `src/Vest/display_link.*`.

| Setting | Value (vest `display_link.h` ↔ display `src/config.h`) |
|---|---|
| SSID / password | `PIPBOY-RADAR` / `vaulttec101` (`DISPLAY_WIFI_SSID`, `DISPLAY_WIFI_PASS` ↔ `WIFI_SSID`, `WIFI_PASS`) |
| Channel, vest IP | 1, `192.168.4.1` (the display gets an address by DHCP, usually `192.168.4.2`) |
| Destination | UDP broadcast `192.168.4.255:4210` (`DISPLAY_UDP_PORT` ↔ `UDP_PORT`), so the vest needs no display address |
| Display mode | `WIFI_AP_MODE 0` (the display joins as a station; it hosted its own AP before) |

Every 100 ms, if a station is connected and there is a fix, the vest broadcasts the text
lines the display already parses (about once a second the `ANC` line comes first):

```
ANC,<x1>,<y1>,<x2>,<y2>,<x3>,<y3>                           radio positions R0..R2, metres
UWB,<seq>,<x_m>,<y_m>,<d1_m>,<d2_m>,<d3_m>,<quality 0-100>  beacon fix, distances of R0..R2
```

- **Display frame:** the vest frame seen from above, in metres: observer at the vest origin,
  +X right, +Y forward. The beacon's height (`z`) is not shown.
- **Quality:** `100 × e^(−fit error / 0.25 m)`, shown on the display as `SIG nn%`.
- No fix (fewer than 3 radios) sends nothing; the display shows the signal as lost after 1.5 s.
- **Timing:** in this Arduino core the Wi-Fi driver and the network stack run on core 0 and the
  ranging loop on core 1, and a send happens only between exchanges. Measured with Wi-Fi on:
  every radio ~40 exchanges/s at 99.9–100 %, unchanged.
- **Reboots:** when the vest reboots, the display rejoins by itself within a few seconds of the
  access point coming back (measured: about 3 s).

### Timeouts and recovery

| Where | Value | What happens |
|---|---|---|
| Vest: wait for Response, wait for Report | 100 ms | Exchange fails; move to the next radio |
| Vest: consecutive failures on one radio | 3 (and 6) | Full re-init of that radio (`[RECOVERY]`) |
| Vest: consecutive failures on one radio | 9, or a failed re-init | Radio goes `[OFFLINE]`; retried every 5 s |
| Vest: timestamp did not change, or distance outside −10 m … 200 m | every exchange | Exchange counts as failed (`bad_result`), so the rows above apply |
| Beacon: wait for Final | 100 ms | Session dropped; receiver re-armed |
| Beacon: no RX activity | 2 s | Receiver re-armed |
| Beacon: RX timestamp equal to the previous one | every frame | Frame dropped (`stale_ts`); no exchange completes, so the 10 s re-init follows |
| Beacon: no completed exchange | 10 s | Full radio re-init (`[RECOVERY]`) |

Neither board reboots itself or hangs on a bad radio. The beacon keeps working through vest
reboots without a reset of its own.

**Rule for anyone editing the driver:** any hard or soft reset returns the DW3000 to its default
registers. Every reset must be followed by `DWM3000.bringUp()` (full `init()`, antenna delay,
sender ID, TX RF settings and a status clear). Bus test **E** shows why: TX_ANTD goes from
16350 back to the default 16405 after a soft reset.

---

## 5. Serial output and troubleshooting

### Vest (115200 baud)

| Line | Meaning | Action |
|---|---|---|
| `> VEST - 3 DWM3000 radios, DS-TWR with beacon ID 1 <` then `R0: ID 10, CS 4, RST 27, position x -8.00 in, y 0.00 in, z 0.00 in` … | Boot banner and radio table | Check that the pins and positions match your hardware |
| `[TRILAT] WARNING: radio positions are placeholders …` | `RADIO_POSITIONS_ARE_PLACEHOLDERS` is `true` | Measure the radio positions (§2, Adding a radio) |
| `[TRILAT] WARNING: radios are (nearly) in a line` / `… plane nearly contains the preferred side direction …` | The radio layout cannot give a location / cannot tell front from back | Move a radio (for example raise the chest radio above the side radios) or fix the positions |
| `[TRILAT] self-test passed …` / `[TRILAT] self-test FAILED: …` | The trilateration code solved known cases correctly / did not | FAILED: the trilateration code is broken; do not trust `Location` |
| `[BRINGUP] Rk (ID 10+k, CS c, RST r)` | Bring-up of radio *k* starts | — |
| `[BRINGUP] DEV_ID 0xDECA0302 OK (attempt n/3)` | SPI to the radio works | — |
| `[BRINGUP] DEV_ID 0x… WRONG (attempt n/3)` | Bad SPI read | `0x00000000` / `0xFFFFFFFF`: radio not answering (power, CS wiring, pin number). Byte-shifted values such as `0xCA030002`: clock or ground glitches; run the bus test |
| `[BRINGUP] RSTn (GPIO r) reads HIGH/LOW after release: …` | Printed after every DEV_ID attempt failed. A powered DW3000 holds RSTn high itself | HIGH: the radio has power; check its CS pin and the MISO/SCK/MOSI wires to it. LOW: no 3V3 or GND at the radio, or RSTn shorted low. A hint only: an unpowered, floating line can read either way |
| `[INFO] PLL is now locked.` / `[INFO] PGF calibration complete.` | The radio's init() succeeded | — |
| `[BRINGUP] Rk FAILED at: <step> (CS c, RST r)` | Bring-up stopped at that step | DEV_ID: wiring or power. IDLE: reset line or power. init(): PLL or PGF failed; check the supply |
| `[BRINGUP] Rk ready (TX antenna delay 16350)` | Radio *k* is online | — |
| `[FAIL] Rk: timeout waiting for Response (consecutive n)` | The beacon did not answer | Is the beacon powered and flashed? Its `[STATS]` shows whether the Poll arrived. If only one radio fails, suspect its antenna, harness or power |
| `[FAIL] Rk: timeout waiting for Report` | The Response arrived but the Report did not | Usually range or RF; check the beacon's `final_timeouts` |
| `[FAIL] Rk: Poll TX failed` / `Final TX failed` | The radio did not report TX done | Radio unconfigured or a power problem; recovery re-inits it |
| `[FAIL] Rk: SPI check (DEV_ID) failed` with `[ERROR] DEV_ID IS WRONG!` | Radio unplugged, unpowered or a bus fault | Check the harness; bus tests A and I |
| `[FAIL] Rk: RX timestamp did not update (stale T4)` / `TX timestamp did not update (stale T1/T5)` / `implausible distance (bad timestamps)` | The exchange completed but its timestamps are invalid (counted as `bad_result`) | Recovery re-inits the radio. Seen when a radio was reset by hand while the vest was running (the chip falls back to default registers). If it keeps happening, power-cycle the radio |
| `[RECOVERY] Rk: full re-init after n failed exchanges` | Automatic re-init (every 3 failures) | None, unless it repeats |
| `[OFFLINE] Rk: <reason>. Retrying every 5000 ms.` | Radio *k* taken out of rotation; the others keep ranging | Fix the radio; it comes back by itself |
| `[ONLINE] Rk is back online` | A retry succeeded | — |
| `[ERROR] No radio came up. Retrying offline radios periodically.` | Every radio failed bring-up | Check the shared SPI lines and the 3.3 V supply |
| `Distances - R0: 40.12 in \| R1: 39.80 in \| R2: 41.03 in` | Every 250 ms: the median distance of each radio | `OFFLINE`: radio out of rotation. `STALE`: no completed exchange in the last 1 s. `INVALID`: no valid sample yet. Only radios showing a number are used for the location |
| `Location  - x (right): 6.10 in, y (forward): 32.40 in, z (up): 3.20 in (fit error 0.80 in, 3 radios)` | Follows every `Distances` line: the beacon's position (§4, Trilateration). `[placeholder radio positions]` at the end means the positions are not measured yet | A large `fit error` means the distances disagree: calibrate (§7), check for multipath |
| `Location  - unknown: need 3 radios with a distance (have 2)` / `radios are (nearly) in a line` | No location possible | Get a third radio ranging, or fix the positions in `include/vest_radios.h` |
| `[WIFI] Access point 'PIPBOY-RADAR' (channel 1) at 192.168.4.1; fixes broadcast to 192.168.4.255:4210` | The display link is up (§4, Display link) | — |
| `[WIFI] ERROR: access point did not start …` | Wi-Fi failed; ranging continues without the display | Power-cycle the vest |
| `[WIFI] stations 1 \| packets sent … \| send errors …` | Every 5 s: stations joined, fixes sent since boot | `stations 0`: the display has not joined (powered? `WIFI_AP_MODE 0`? same SSID/password?). Packets stop growing: no fix (see `Location`). `send errors` growing: Wi-Fi problem |
| `[STATS] R0 online  attempts … ok … (99.9%) timeout … tx_fail … rx_err … ignored … spi_err … bad_result … reinit …` | Per-radio counters since boot, every 5 s | Healthy: ok ≥ 95 %. High `rx_err`: RF or power. High `ignored`: another device on air, or a stale frame. `spi_err` > 0: bus or power fault. `bad_result` > 0: invalid timestamps (see `[FAIL]` above) |

### Beacon (115200 baud)

| Line | Meaning | Action |
|---|---|---|
| `> BEACON 1 - DS-TWR responder for vest radio IDs 10..17 <` | Boot banner | — |
| `[BRINGUP] DEV_ID 0xDECA0302 OK (attempt 1/3)` … `[INFO] Radio bring-up complete.` | Radio initialised | — |
| `[ERROR] Radio bring-up failed at: <step>` then `… retrying in 2 s` | The beacon's radio is not answering | Wiring or power on the beacon |
| `[STATS] up Ns \| polls 10:n 11:n \| reports 10:n 11:n \| final_timeouts … rx_errors … ignored … tx_fail … stale_ts … reinit …` | Every 5 s: Polls received and Reports sent per vest radio ID, since boot | A vest radio missing from `polls` is not being heard; check its TX path (antenna, power). `polls` ≫ `reports`: Finals are lost (see `final_timeouts`). `stale_ts` growing: the beacon's RX timestamp is stuck; it re-inits itself after 10 s without an exchange |
| `[RECOVERY] No completed exchange for 10000 ms; full radio re-init` | Self-recovery while idle | Normal while the vest is off; otherwise investigate |

Set `VERBOSE_EXCHANGE 1` at the top of either `main.cpp` to log every ignored frame (and,
on the beacon, every completed exchange). This slows the loop down; use it only for debugging.

---

## 6. Bus self-test (`vest_bustest`)

Flash it to the **vest** ESP32 when radios misbehave. It uses the same radio table
(`include/vest_radios.h`), sends no ranging traffic and needs no beacon.

| Output | Test | Healthy result | Failure means |
|---|---|---|---|
| `Rk bring-up: OK` | Full bring-up of each radio | `OK` | See the `[BRINGUP]` rows above |
| `[A] <speed> Rk DEV_ID bad 0/N` | Alternating DEV_ID reads across radios | 0 bad | Bus contention, CS wiring, signal integrity |
| `[B] <speed> Rk TX_ANTD echo bad 0/N` | A different value written to each radio, read back alternately | 0 bad | Writes reaching the wrong radio (CS), or MISO contention |
| *(A and B repeat at `250kHz`, `1MHz`, `4MHz`)* | SPI speed sweep | 0 bad at every speed | Fails only at 4 MHz: wiring length or signal integrity. Fails at 250 kHz too: not a speed problem |
| `[D] hard reset of Rj -> Rk TX_ANTD 0x… (…)` | Reset isolation | Rk's value survives | RST lines shared or shorted |
| `[E] R0 CHAN_CTRL … -> …, TX_ANTD … -> … after softReset()` | Does a soft reset discard the configuration? | It does (expected): proves init() must follow every reset | — |
| `[H] Rk <when> SYS_CFG … TX_FCTRL … CHAN_CTRL … TX_ANTD … TX_POWER …` | RF configuration register dump | Same values on every radio (CHAN_CTRL `0x94A` = channel 5, codes 9/9) | A radio configured differently |
| `[I] Rk in RX, SPI <Hz>: DEV_ID bad 0/N` | DEV_ID reads while that radio's receiver is on | 0 bad | Clean in A but bad here: **power or ground problem on that radio** (RX draws more current) |
| `[F] Rk alone in RX for N ms: good frames …, RX errors …` | Listens for traffic | Few errors | Many RX errors: noise or power |
| `[G] Rj -> Rk loopback: TX done …, received OK …` | One vest radio transmits, another receives | Received ≈ sent | A radio that cannot transmit or receive |

After setup it keeps repeating **I** and **F** every few seconds, so you can wiggle a harness
while watching the log.

---

## 7. Antenna-delay calibration

Every radio has a TX antenna delay (in DW time units) that shifts all its timestamps. The value
16350 is an uncalibrated default, so each radio has a constant offset, and readings below about
0.5 m are unreliable anyway (near field). Calibrate each **vest** radio against the beacon:

1. Put the beacon and the vest at a tape-measured distance, for example **1.00 m**, antennas
   facing, line of sight, both at least 1 m above the floor and away from metal.
2. Let each radio collect a few hundred exchanges (a few seconds) and read its median from the
   `Distances` line. Average the medians of several runs.
3. For radio *k*: `error_cm = measured_cm − true_cm`. Raising one device's TX antenna delay by
   1 unit shortens the distance by about **0.235 cm** (15.65 ps × c / 2). So:
   `new_delay = old_delay + error_cm / 0.235` (rounded), entered in `include/vest_radios.h`.
4. Re-flash, then check at 1 m and 2 m. The goal is within about ±10 cm of the tape measure.

The beacon's delay (`BEACON_TX_ANTENNA_DELAY` in `src/Beacon/main.cpp`) adds the same offset to
every vest radio, so leave it at 16350 and calibrate the vest radios. The RX antenna delay is
not set by this firmware (chip default); per-radio TX calibration absorbs it.

---

## 8. Repository layout

| Path | Contents |
|---|---|
| `platformio.ini` | Envs `vest`, `beacon`, `vest_bustest` |
| `include/uwb_config.h` | Over-the-air IDs and frame types shared by both firmwares |
| `include/vest_radios.h` | The vest's radio table (CS, RST, antenna delay and position per radio) |
| `lib/DWM3000/` | Register-level DWM3000 driver, one copy for every firmware; each call documented in `DWM3000.h` |
| `src/Vest/main.cpp` | Bring-up, switching, failure policy and output for the vest |
| `src/Vest/ranging_filter.*` | Per-radio range result and 30-sample median filter |
| `src/Vest/trilateration.*` | Beacon position from the radios' distances, and its boot self-test |
| `src/Vest/display_link.*` | Wi-Fi access point and the UDP stream to the PIP-RADAR display |
| `src/Beacon/main.cpp` | Responder state machine and self-recovery |
| `src/VestBusTest/main.cpp` | Bus self-test |
| `py_script/serial_logger.py` | Saves a serial port to `py_script/serial_logs/` |
| `py_script/floor_view.py`, `tcp_socket.py` | Upstream Wi-Fi/TCP visualiser (not fed by this firmware) |

---

## 9. Known limitations

- **Antenna delays are uncalibrated** (TX 16350 on every radio; RX delay not set). Expect a
  constant offset per radio until §7 is done.
- Timestamps are handled as int32, so any interval over about 33.6 ms would overflow. An
  exchange takes about 8 ms, so this only matters if long delays are added inside it.
- **Radio positions are placeholders** (two side radios and a chest radio), so the printed
  location is not real until they are measured (§2, Adding a radio).
- The display firmware (PIP-RADAR) is a separate project; its Wi-Fi settings must be kept in
  step with `src/Vest/display_link.h` by hand.
- The Wi-Fi password is a fixed, shared default (`vaulttec101`); change it on both sides for
  anything beyond a demo.
- With 3 radios the beacon is always placed on the forward side of the radios' plane; a beacon
  behind the wearer appears mirrored in front. A fourth radio out of that plane removes this.
