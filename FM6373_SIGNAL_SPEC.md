# 128×64 FM6373 + TC7559KB HUB75 Panel — Verified Wire-Level Signal Specification

This document specifies the exact HUB75 signal behavior that successfully drove the **128×64 `FM6373` + `TC7559KB` (`74HC245KAJ`)** panel on a **Raspberry Pi 5 + Active3 Triple Bonnet** using [`kingdo9/rpi-rgb-led-matrix_pwm_experiment`](https://github.com/kingdo9/rpi-rgb-led-matrix_pwm_experiment) (`master` branch, v0.25).

All protocol timings, bit orders, and register values below are extracted directly from the working library source files:
- `lib/spwm/spwm-panel-config.cc`
- `lib/spwm/spwm-panel-registers.cc`
- `lib/spwm/spwm-helpers.cc` & `lib/spwm/spwm-helpers.h`
- `lib/spwm/registertest/data/fm6373.profiles`
- `spwm.md` & `lib/Makefile` (`--led-rp1-pio=0` RP1 RIO backend)

---

## 1. Verified Working Raspberry Pi 5 Configurations

Three configurations in the Pi 5 autotest produced a crisp, identical, full-screen image (1px white border on all 4 edges, correct R/G/B/W bars, legible text):

| Test | Scan | Row Addr Type | Data Layout | Register Profile | Slowdown |
|---:|---:|---:|---:|---|---:|
| **#11** *(primary baseline)* | `64` (1/64) | `1` (shift-reg A+C) | `3` (L3 serial both) | `6` (`fm6373_regtype6`: `FM6373 + TC7559KB 1/64`) | `1` |
| **#12** | `64` (1/64) | `2` (shift-reg A+B+C) | `3` (L3 serial both) | `6` (`fm6373_regtype6`) | `1` |
| **#14** | `64` (1/64) | `1` (shift-reg A+C) | `3` (L3 serial both) | `2` (`fm6373_regtype2`: `DP32020B 1/64`) | `1` |

Exact working Pi 5 command line (`#11`):
```bash
--led-rows=64 --led-cols=128 --led-scan-mode=0 --led-gpio-mapping=regular \
--led-brightness=40 --led-rp1-pio=0 --led-slowdown-gpio=1 --led-pwm-bits=11 \
--led-limit-refresh=60 --led-no-busy-waiting \
--led-panel-type=fm6373 --led-spwm-scan=64 --led-spwm-row-addr-type=1 \
--led-spwm-data-layout=3 --led-spwm-register-config=6
```

---

## 2. Physical Panel Architecture & Pin Mapping

### Panel Hardware
- **Resolution:** `128 × 64` pixels
- **Column Driver IC:** `FM6373` (16 constant-current S-PWM channels per chip → `128 / 16 = 8` cascaded chips per color channel)
- **Row Driver IC:** `TC7559KB` (shift-register row driver driven via `A`, `B`, `C`; no binary `D`/`E` decode)
- **Input Level Buffers:** `74HC245KAJ` (non-inverting 8-bit bus transceivers)
- **Scan Rate:** `1/64` (`64S` — 1 physical row active at a time across all 64 rows)
- **Column Data Wiring (`L3`):** Full-width 128-column serial chain; identical data is driven simultaneously onto both `RGB1` (`R1, G1, B1`) and `RGB2` (`R2, G2, B2`).

### HUB75 Connector Pinout & Mapping Comparison

| HUB75 Pin | Signal | Role on `FM6373 + TC7559KB` | Pi 5 Active3 (`regular` Port 1) | ESP32-Trinity Default |
|---:|---|---|---:|---:|
| 1 | `R1` | Serial Red data (broadcast with `R2`) | BCM GPIO 11 | GPIO 25 |
| 2 | `G1` | Serial Green data (broadcast with `G2`) | BCM GPIO 27 | GPIO 26 |
| 3 | `B1` | Serial Blue data (broadcast with `B2`) | BCM GPIO 7 | GPIO 27 |
| 4 | `GND` | Logic Ground | GND | GND |
| 5 | `R2` | Serial Red data (identical to `R1` in `L3`) | BCM GPIO 8 | GPIO 14 |
| 6 | `G2` | Serial Green data (identical to `G1` in `L3`) | BCM GPIO 9 | GPIO 12 |
| 7 | `B2` | Serial Blue data (identical to `B1` in `L3`) | BCM GPIO 10 | GPIO 13 |
| 8 | `E` / `GND` | Unused (drive `LOW`) | BCM GPIO 15 | GPIO 18 |
| 9 | `A` | Shift-register row clock (`R_CLK` — 2-`CLK` pulse per row) | BCM GPIO 22 | GPIO 23 |
| 10 | `B` | Shift-register row lead/blank pulse (`B`, used in type 2; `LOW` in type 1) | BCM GPIO 23 | GPIO 19 |
| 11 | `C` | Shift-register row-0 data token (`DIN` — `HIGH` only on `63 → 0` wrap) | BCM GPIO 24 | GPIO 5 |
| 12 | `D` / `GND` | Unused (drive `LOW`) | BCM GPIO 25 | GPIO 17 |
| 13 | `CLK` | Master shift clock (`DCLK`) — **rising-edge active** | BCM GPIO 17 | GPIO 16 |
| 14 | `LAT` | Latch / command strobe (`LE`) — **active HIGH** | BCM GPIO 4 | GPIO 4 |
| 15 | `OE` | Grayscale / scan clock (`GCLK`) — **active HIGH bursts in `spwm-helpers.cc`** | BCM GPIO 18 | GPIO 15 |
| 16 | `GND` | Logic Ground | GND | GND |

*(Both the Active3 bonnet and the ESP32-Trinity use non-inverting `74HCT245` 3.3V→5V level shifters on all signal lines, and the Pi 5 command ran without `--led-inverse`, so a logical `1` in `SetBits`/`WriteMaskedBits` is `+5V` at the HUB75 header and `0` in `ClearBits` is `0V`.)*

---

## 3. Low-Level Clocking Primitive (`spwm_clock_pulse`)

Every normal clock emitted by `spwm-helpers.cc:1581-1615` executes the exact sequence:

1. **Setup data & control lines while `CLK = 0`:**
   - Set `R1, G1, B1, R2, G2, B2` to the bit value for this clock.
   - Set `A, B, C` if the blanking waveform changes on this clock.
   - Set `LAT = 1` if this clock is part of a latch window (otherwise `LAT = 0`).
   - If an `OE` burst is armed (`oe_remaining > 0`), assert `OE = 1` **before** the `CLK` rising edge.
2. **Pulse `CLK`:**
   - Drive `CLK = 1` (rising edge samples `RGB`, `LAT`, `OE`, and shift-reg inputs).
   - Drive `CLK = 0` (falling edge).
3. **Post-clock `OE` release (`FM6373` style, `pulse_each_clock = false`):**
   - Decrement `oe_remaining`. Only when `oe_remaining` reaches `0` (after all 4 or 12 clocks of the burst), drive `OE = 0`.
   - Between bursts, `OE` remains continuously `0`.

```
RGB / A,B,C / LAT : ====X======== VALID ========X====
OE (during burst) : ____/‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾‾\____  (held HIGH across all 4 or 12 CLKs)
CLK               : ________/‾‾‾‾‾‾‾\________________  (rising edge latches data)
```

---

## 4. Complete Per-Frame Sequence (`144,024` Clocks/Frame for `#11`)

Each frame emitted by `spwm_dump_to_matrix()` (`spwm-helpers.cc:3389-3581`) consists of **7 strictly ordered phases**:

| Phase | Name | Clocks (`#11`, type 1) | Clocks (`#12`, type 2) | Summary |
|---|---|---:|---:|---|
| **1** | Pre-frame `LAT` bursts | `31` | `31` | `LAT` held HIGH for `3`, `11`, `14` `CLK`s (each followed by `1` `LAT=0` separator `CLK`) |
| **2** | 5 Register blocks | `640` | `640` | `5 × 128` clocks (`0x00AA`, `0x01AA`, 1 rotating RGB word, `0x0055`, `0x0155`), `LAT=1` on last 5 clks |
| **3** | Standalone initial `OE` burst | `12` | `12` | `OE=1` for `12` `CLK`s (`RGB=0, LAT=0, A/B/C=0`); sets `scan_phase = 12` (type 1) or `110` (type 2) |
| **4** | Grayscale pixel upload | `131,072` | `131,072` | `64 rows × 16 ch × 8 chips × 16 bits` MSB-first, concurrent `112`-clk row/OE scan |
| **5** | Post-upload `OE` drain | `0` *(0–3)* | `0` *(0–3)* | Finishes any in-flight 4-clk `OE` window (`0` for 128×64: ends at `row=18, phase=44` or `30`) |
| **6** | Free-run hold scan | `7,168` | `7,168` | `1` extra full 64-row scan (`64 × 112` clks) with `RGB=0, LAT=0` so frame stays lit |
| **7** | Row-0 wrap alignment + idle | `5,101` + `300 µs` | `5,115` + `300 µs` | Scans from `row=18` until `63 → 0` wrap pulse completes (`phase=104`, `wrap_elapsed=9`), clears all lines to `0`, sleeps `300 µs` with `CLK=0` |
| **Total** | | **`144,024` clks** + `300 µs` | **`144,038` clks** + `300 µs` | At 60 Hz (`16.67 ms` period) → **~8.80 MHz average `CLK`** during active burst |

---

### Phase 1: Pre-Frame `LAT` Command Bursts (`spwm_send_lat_pulses`)

Defined in `SPWM_FM6373_INIT_STEPS` (`spwm-panel-config.cc:107-117`) and `spwm_send_lat_pulses()` (`spwm-helpers.cc:1264-1291`), preceded by `io->ClearBits(h.output_enable)` (`OE = 0`):

Three consecutive `LAT` bursts with **`pulses = 3`**, **`11`**, **`14`**, `row = 0`, and **`space_clocks = 0`**. Each call executes:
1. `ClearBits(all_rgb)`; `ClearBits(strobe)`; `ClearBits(clock)` — pulls `CLK` from `1 → 0` if the previous `spwm_send_lat_pulses()` left `CLK = 1` (while `LAT` is already `0`).
2. `SetBits(strobe)` (`LAT = 1`).
3. Loop `N` times (`N = 3`, then `11`, then `14`): `SetBits(clock); ClearBits(clock);` (`N` full `0 → 1 → 0` `CLK` pulses while `LAT = 1`).
4. `ClearBits(strobe)` (`LAT = 0` while `CLK = 0`).
5. `SetBits(clock)` (`line 1289`) + `spwm_set_row_bits(0)` (`A..E = 0`) — **`CLK` rises `0 → 1` with `LAT = 0` and stays HIGH** until the very start of the next step (`ClearBits(clock)` in step 1 of the next burst, or `spwm_begin_register_stream()` at `spwm-helpers.cc:1201-1203` for Register Block 1), which pulls `CLK` `1 → 0` while `LAT = 0`.

Because every `LAT` transition occurs while `CLK = 0`, the exact edge order across all 3 bursts + Register 1 entry is **topologically identical** to `31` full clock cycles:

```
Burst 1 (3 LAT clks):   LAT=1 for 3 CLKs (rising+falling) | LAT=0 for 1 CLK (rising, then falling on Burst 2 entry)
Burst 2 (11 LAT clks):  LAT=1 for 11 CLKs                 | LAT=0 for 1 CLK (rising, then falling on Burst 3 entry)
Burst 3 (14 LAT clks):  LAT=1 for 14 CLKs                 | LAT=0 for 1 CLK (rising, then falling on Reg 1 entry)
```

---

### Phase 2: 5 Register Configuration Blocks (`spwm_send_register` / `spwm_send_rgb_register`)

Immediately after the `14`-clock `LAT` burst, **5 register blocks** are shifted. Every block has:
- **Length:** `8 chips × 16 bits = 128` clocks (same 16-bit word repeated `8` times, MSB `bit 15` down to LSB `bit 0` per chip).
- **Latch (`LAT`) overlap:** `LAT = 0` for clocks `0..122` (`123` clocks), then **`LAT = 1` for the final `5` clocks (`123..127`)**, then `LAT = 0` immediately after clock `127` with `CLK = 0`.
- **Spacer clocks after each block:** `0` (`space_clocks = 0`).
- **Row pins (`A..E`) & `OE`:** All `0`.

| Block | Type | Payload (repeated 8×) | RGB Lanes |
|---:|---|---|---|
| **1** | Fixed unlock A | `0x00AA` | Broadcast identically to all 6 lanes (`R1,G1,B1,R2,G2,B2`) |
| **2** | Fixed unlock B | `0x01AA` | Broadcast identically to all 6 lanes |
| **3** | Rotating RGB | `REG_R[i]`, `REG_G[i]`, `REG_B[i]` (`i = frame % 47`) | `REG_R[i]` → `R1,R2`; `REG_G[i]` → `G1,G2`; `REG_B[i]` → `B1,B2` |
| **4** | Fixed lock A | `0x0055` | Broadcast identically to all 6 lanes |
| **5** | Fixed lock B | `0x0155` | Broadcast identically to all 6 lanes |

> **Important:** One word of the 47-word table is sent per frame (`i` increments `0..46` and wraps). All 47 registers are fully programmed within the first **47 frames** (~0.8 seconds at 60 FPS), and continuously refreshed thereafter.

#### Verified 47-Word Register Table — `fm6373_regtype6` (`FM6373 + TC7559KB 1/64`, Test `#11`/`#12`)

- **Red (`R1, R2`):**
  ```
  0000 0100 023f 033f 0402 0508 0602 0716 0816 0900 0a00 0b00 0c0b 0d01 0e04 0f01
  10c2 1121 1201 1300 1400 1500 1600 17f0 181f 1900 1a1f 1b10 1cd4 1d06 1e42 1f20
  2044 2101 221c 7000 7100 7200 7300 7400 f000 f100 f200 f300 f400 f500 2300
  ```
- **Green (`G1, G2`):**
  ```
  0000 0100 023f 033f 0402 0508 0602 0716 0816 0900 0a00 0b00 0c0d 0d01 0e04 0f01
  10c2 1121 1201 1300 1400 1500 1600 17f0 181f 1990 1a1f 1b10 1cd4 1d32 1e4b 1f20
  204d 2101 221c 7000 7100 7200 7300 7400 f000 f100 f200 f300 f400 f500 2300
  ```
- **Blue (`B1, B2`):**
  ```
  0000 0100 023f 033f 0402 0508 0602 0716 0816 0900 0a00 0b00 0c11 0d00 0e04 0f01
  10c2 1121 1201 1300 1400 1500 1600 17f0 181f 1980 1a1f 1b10 1ccf 1d3a 1e4c 1f20
  204d 2101 221c 7000 7100 7200 7300 7400 f000 f100 f200 f300 f400 f500 2300
  ```
*(Note: `0x023f` sets `scan_rows - 1 = 0x3f = 63` → 1/64 scan; `0x0716`/`0x0816` configure `TC7559KB` blanking. Verified verbatim against `fm6373.profiles` line 7.)*

#### Alternative Verified 47-Word Register Table — `fm6373_regtype2` (`DP32020B 1/64`, Test `#14`)

- **Red (`R1, R2`):**
  ```
  0000 0100 023f 033f 0402 0508 0602 0710 0810 0900 0a00 0b00 0c01 0d03 0e02 0f11
  10c2 1121 1201 1300 1400 1500 1600 17f0 181f 1900 1a1f 1b10 1cbe 1d0e 1e42 1f24
  2008 2101 221c 5400 5400 5400 5400 5400 5403 5403 5403 5403 5403 5403 2300
  ```
- **Green (`G1, G2`):**
  ```
  0000 0100 023f 033f 0402 0508 0602 0710 0810 0900 0a00 0b00 0c08 0d03 0e04 0f11
  10c2 1121 1201 1300 1400 1500 1600 17f0 181f 1950 1a1f 1b10 1cbe 1d0e 1e46 1f20
  2008 2101 221c 5400 5400 5400 5400 5400 5403 5403 5403 5403 5403 5403 2300
  ```
- **Blue (`B1, B2`):**
  ```
  0000 0100 023f 033f 0402 0508 0602 0710 0810 0900 0a00 0b00 0c08 0d01 0e04 0f11
  10c2 1121 1201 1300 1400 1500 1600 17f0 182f 1900 1a1f 1b10 1cbe 1d0e 1e48 1f20
  2010 2101 221c 5400 5400 5400 5400 5400 5403 5403 5403 5403 5403 5403 2300
  ```

---

### Phase 3: Standalone Initial `OE` Burst (`spwm_start_initial_oe_phase`)

1. Clear `RGB`, `LAT`, `CLK`, `A/B/C` to `0`.
2. Hold **`OE = 1`** for **`12` consecutive `CLK` pulses**, then set **`OE = 0`**.
3. Initialize scan state before Phase 4:
   - `scan_row = 0`
   - `wrapped_to_row_zero = false`
   - `oe_remaining = 0`
   - `scan_phase = (regular_oe_arm + 12) % 112`:
     - **Type 1 (`#11`):** `regular_oe_arm = 0` → **`scan_phase = 12`**
     - **Type 2 (`#12`):** `regular_oe_arm = 98` → **`scan_phase = 110`**

---

### Phase 4: Pixel Grayscale Upload (`spwm_upload_framebuffer_shiftreg`)

Uploads `64 × 128 = 8,192` pixels × `16` bits = **`131,072` clocks**.

#### Exact Loop Nesting & Pixel Mapping (`L3` Full-Height Serial)
```
for row  = 0 .. 63:            // top-to-bottom physical rows
  for ch = 0 .. 15:            // channel 0..15 within each FM6373 chip
    clear CLK, LAT, RGB
    for chip = 0 .. 7:         // 8 cascaded chips across 128 columns
      x = chip * 16 + ch       // pixel column 0..127
      (R16, G16, B16) = 16-bit gamma-corrected pixel at (x, row)
      for bit = 15 down to 0:  // MSB first (bit 15 -> bit 0)
        1. Run pre-clock row/OE scan step (see Phase 5 below)
        2. If (chip == 7 && bit == 0): LAT = 1, else LAT = 0
        3. Drive R1=R2=R16[bit], G1=G2=G16[bit], B1=B2=B16[bit]
        4. Emit 1 CLK pulse (with OE gate active if oe_remaining > 0)
        5. Clear LAT = 0
        6. scan_phase = (scan_phase + 1) % 112
```
- **Bit alignment & CIE1931 scaling (`spwm-helpers.cc:2017-2028`):** With `--led-pwm-bits=11 --led-brightness=40`, the Pi 5 maps each 8-bit subpixel through CIE1931 luminance scaling (`0..2047`) and places those 11 bits into `word_gpio_bits[15:5]` (`MSB = bit 15`, `LSB of 11-bit value = bit 5`) with **`word_gpio_bits[4:0] = 0`**.
- **`LAT` during upload (`spwm-helpers.cc:2615-2625`):** Asserted `HIGH` **before** `RGB`/`CLK` on the final bit of every 128-clock channel group (`chip == 7 && bit == 0`), clocked once, then cleared `LOW` **immediately after `CLK` falls**, with **`0` LAT-low spacer clocks** (`rgb_upload_lat_spacer_clk_count = 0`).
- **Pi 5 software cadence note (`spwm-helpers.cc:2358-2407`):** Because the Pi 5 RP1 RIO backend bit-bangs from C++, `CLK` rests `LOW` briefly (~30–80 ns) every **16 clocks** while `spwm_repack_pixel_block_gpio_bits()` prepares the next chip, and every **128 clocks** while `ClearBits(clock | strobe | rgb_mask)` resets the channel group.
- **Upload end state (`131,072 = 1,170 × 112 + 32` clocks):**
  - Type 1 (`start phase = 12`): ends at **`scan_row = 18`, `scan_phase = 44`, `oe_remaining = 0`**.
  - Type 2 (`start phase = 110`): ends at **`scan_row = 18`, `scan_phase = 30`, `oe_remaining = 0`**.

---

### Phase 5: Concurrent Row-Scan & `OE` Timing (`112`-Clock Row Period)

Throughout **Upload (Phase 4)**, **Free-Run (Phase 6)**, and **Wrap Alignment (Phase 7)**, every `CLK` advances `scan_phase` modulo **`ROW_CLKS = 112`**.
*(Note: Although `SPWM_FM6373_SETTINGS` sets `auto_tune_oe_gaps = true`, `spwm.md` lines 251–270 specify that `SPWM_AUTO_TUNE_OE_GAPS` only applies to `--led-spwm-row-addr-type=0`. For shift-register modes `row_addr_type = 1` and `2`, both `oe_during_upload_clk_count` and `oe_after_upload_clk_count` remain strictly fixed at **`112` clocks**.)*

- `ADVANCE_PHASE = 112 - 16 = 96` (last 16 clocks `96..111` are the row-blanking window, `blank_phase = scan_phase - 96 ∈ [0..15]`).
- At `scan_phase == 96`, `scan_row` increments modulo `64`. When `scan_row` wraps from `63 → 0`, `wrapped_to_row_zero = true` for that blanking window (`96..111`); for all other transitions (`0→1 .. 62→63`), `wrapped_to_row_zero = false`.
- `A` pulse is centered in the 16-clock blanking window: `blank_phase ∈ [7, 9)` → **`scan_phase = 103, 104`** (2 clocks wide).

#### Waveform for `row_addr_type = 1` (Test `#11` — verified working)
```
scan_phase:  0  1  2  3  4 ... 95 | 96 ... 102 | 103 104 | 105 ... 111
OE (GCLK):   1  1  1  1  0 ...  0 |  0 ...   0 |   0   0 |   0 ...   0
A:           0  0  0  0  0 ...  0 |  0 ...   0 |   1   1 |   0 ...   0
B:           0  0  0  0  0 ...  0 |  0 ...   0 |   0   0 |   0 ...   0
C (normal):  0  0  0  0  0 ...  0 |  0 ...   0 |   0   0 |   0 ...   0
C (63->0):   0  0  0  0  0 ...  0 |  0 ...   0 |   1   1 |   0 ...   0
```

#### Waveform for `row_addr_type = 2` (Test `#12` — also verified working)
`oe_arm_phase = 96 + 5 - (4 - 1) = 98`; `B` leads `A` by 2 clocks (`blank_phase ∈ [5, 9)` → `scan_phase = 101..104`):
```
scan_phase:  0 ... 97 | 98 99 100 | 101 102 | 103 104 | 105 ... 111
OE (GCLK):   0 ...  0 |  1  1   1 |   1   0 |   0   0 |   0 ...   0
A:           0 ...  0 |  0  0   0 |   0   0 |   1   1 |   0 ...   0
B:           0 ...  0 |  0  0   0 |   1   1 |   1   1 |   0 ...   0
C (63->0):   0 ...  0 |  0  0   0 |   1   1 |   1   1 |   0 ...   0
```

---

### Phases 6 & 7: Free-Run, Row-0 Alignment, and Inter-Frame Idle

1. **Drain upload `OE`:** If `oe_remaining > 0`, clock `RGB=0` until `oe_remaining == 0`, then set `OE = 0`.
2. **Free-run (`extra_row_cycles = 1`):** Clock `1 × 64 × 112 = 7,168` clocks with `RGB = 0, LAT = 0` while continuing the exact 112-clock row/OE waveform above, then drain any in-flight `OE`.
3. **Align end-of-frame to row-0 wrap (`spwm_align_frame_end_to_row_wrap`, `spwm-helpers.cc:2695-2767, 3548-3568`):**
   - Starting from `scan_row = 18` (`scan_phase = 44` in type 1, or `30` in type 2), continue clocking `RGB = 0, LAT = 0` through `46` row advances (`18→19 .. 63→0`).
   - When `scan_row` wraps `63 → 0` at `scan_phase = 96` (`wrapped = true`, `wrap_elapsed = 0`), emit **`9` clocks** (`scan_phase = 96..104`, `wrap_elapsed == A_PULSE_END = 9`) and `break` right after `scan_phase = 104` finishes (`52 + 45×112 + 9 = 5,101` clocks for type 1; `66 + 45×112 + 9 = 5,115` clocks for type 2).
   - For type 1, `row_before_oe = true` during align (which keeps `advance_phase = 96` and `oe_arm_phase = 0` unchanged). For type 2, `OE` arming at `scan_phase = 98` is suppressed once `wrapped == true` so the final wrap cycle stays dark.
4. **End-of-frame release & `300 µs` quiet `CLK = 0` gap (`spwm-helpers.cc:3572-3580`):**
   - Immediately after `scan_phase = 104` (where `A = 1, C = 1` were held HIGH for clocks `103` and `104`), `ClearBits(rgb_mask | strobe | clock)` and `WriteMaskedBits(0, a | b | c | d | e)` drive **`A = 0, C = 0` (falling edge of the row-0 shift pulse!) and all other lines `LOW` while `CLK = 0`**.
   - Sleep **`300 µs`** (`frame_end_sleep_us = 300`; on Pi 5 `--led-limit-refresh=60` also paces the total frame-to-frame period to `16,667 µs`) with **`CLK` completely stopped at `0`** before starting the next frame's Phase 1.

---

## 5. Clock Speed, Refresh Timing, and Pi 5 vs ESP32-Trinity Comparison

| Parameter | Working Pi 5 (`#11`, `slowdown=1`) | Prev ESP32 Direct-GPIO (`nops=14`) | Prev ESP32 I2S1 Circular DMA (`div=10`) | Target ESP32 I2S1 Frame-Burst DMA (`div=5`) |
|---|---|---|---|---|
| **Clocks / frame** | `144,024` | `144,024` | `144,028` (4 extra dummy `CLK`s) | **`144,024`** *(exact)* |
| **Effective `CLK` freq** | **~8.8–12 MHz** (60 FPS paced) | **~0.92 MHz** *(~10× too slow)* | **4.00 MHz** *(had mid-frame underruns)* | **`8.00 MHz`** (`6.67` or `10.0 MHz` selectable) |
| **Row / `GCLK` period (`112` clks)** | **~9.3–12.7 µs** | **~122 µs** | **28.0 µs** | **`14.0 µs`** (`11.2 µs` at 10 MHz) |
| **Active burst + frame rate** | **~12–16 ms** (60.0 FPS) | **158 ms** (6.3 FPS) | **36.0 ms** (27.8 FPS) | **`18.0 ms` + `300 µs` = 54.6 FPS** (`60+ FPS` at 10 MHz) |
| **Inter-frame `CLK=0` pause** | **`300 µs`** (`CLK` stopped LOW) | `~2,000 µs` | **`0 µs` (`CLK` never stopped!)** | **`300 µs` (`CLK` stopped LOW at EOF)** |
| **`DATA` vs `CLK` rising edge** | Setup before `CLK↑`, hold across `CLK↑` | Setup before `CLK↑` | Tested both (`default` was inverted) | **`invert_pclk = false` (`DATA` changes on `CLK↓`, stable on `CLK↑`)** |

### Root-Cause Differences Identified Between Working Pi 5 and Previous ESP32-Trinity Tests
1. **ESP32-Trinity `5V` Level-Shifter Rail Isolation (Hardware Check First):** On Brian Lough's ESP32-Trinity, USB-C powers the 3.3V ESP32 logic (so Wi-Fi, OTA, and DMA logs run normally), **but USB-C is isolated from the `5V` matrix/buffer rail by default** unless external `5V` is connected to the Trinity's barrel jack / screw terminals (or the board's *Diode Bypass* jumper is bridged). If the panel is powered directly by an external PSU while the Trinity is powered only via USB-C, the Trinity's `74HCT245` buffers receive no `5V` rail / shared reference and output `0V` on all HUB75 pins.
2. **Missing `300 µs` `CLK=0` Frame Boundary & Mid-Frame Underrun Drift in Circular DMA:** Continuous circular I2S DMA never stopped `CLK` between frames (`0 µs` vs `300 µs`) and any single half-buffer underrun replayed stale `LAT`/`A`/`C`/`OE` pulses mid-frame, desynchronizing the 64-row `TC7559KB` shift register and `FM6373` command state.
3. **10× Too-Slow `GCLK` (`OE`) Rate in Previous Direct-GPIO Build:** At `920 kHz` (`6.3 FPS`), `GCLK` bursts occurred every `122 µs` instead of `~10–14 µs`, starving `FM6373`'s internal PWM grayscale heartbeat.
