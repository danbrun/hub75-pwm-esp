# FM6373 S-PWM HUB75 Display Driver for ESPHome (ESP32 / ESP-IDF)

An **ESPHome `external_components` display driver** for **128×64 `FM6373` + `TC7559KB` (1/64 scan, full-width serial chain, `A B C CLK LAT OE`)** S-PWM HUB75 LED matrix panels on the classic **ESP32** (including **Brian Lough's ESP32-Trinity**), built for the **ESP-IDF** framework.

## Why a Dedicated Driver?

Standard HUB75 DMA libraries (`ESP32-HUB75-MatrixPanel-DMA`) assume "dumb" shift-register panels driven with Binary Code Modulation (BCM). Panels built around the **FineMade FM6373** S-PWM column driver and **TC7559KB** shift-register row driver have internal SRAM and on-chip PWM generators, and require:

- Per-frame `LAT` command bursts (`3`, `11`, `14` clocks)
- 5 register blocks (`0x00AA`, `0x01AA`, rotating 47-word per-channel R/G/B calibration sequence, `0x0055`, `0x0155`) latched with 5 tail `LAT` clocks
- A 12-clock standalone initial `OE` burst
- Interleaved `OE` bursts (4 clocks per 112-clock row period) and `TC7559KB` shift-register `A`/`C` blanking pulses
- Full-width serial 16-bit CIE1931 (`11-bit` left-aligned `[15:5]`) grayscale pixel streaming (`channel = 0..15`, `chip = 0..7`)
- Clean row-0 wrap alignment followed by a `300 µs` quiet inter-frame reset window (`CLK` stopped)

See [FM6373_SIGNAL_SPEC.md](FM6373_SIGNAL_SPEC.md) for the complete wire-level timing specification verified against a Raspberry Pi 5 + Active3 Bonnet.

This component uses the classic ESP32's **I2S1 parallel 16-bit LCD master mode** in **finite Frame-Burst DMA** (`144,024` protocol clocks per frame + `300 µs` quiet reset gap) backed by precomputed `7,168`-clock periodic control tables on **Core 1** (~30–60 µs refill per 4,096-sample half-buffer, zero underruns at `8.0–10.0 MHz`, < 10% Core 1 CPU), leaving Core 0 free for ESPHome Wi-Fi, Home Assistant API, and OTA updates. Total internal DRAM footprint is ~82 KB—no PSRAM required.

---

## Quick Start

Add the component to your ESPHome YAML (see [example-esp32-trinity.yaml](example-esp32-trinity.yaml) for a full config with Home Assistant brightness and power controls):

```yaml
esp32:
  board: esp32dev
  framework:
    type: esp-idf

external_components:
  - source:
      type: git
      url: https://github.com/YOUR_USERNAME/hub75-pwm-esp
      ref: main
    components: [fm6373_hub75]

display:
  - platform: fm6373_hub75
    id: matrix_display
    width: 128
    height: 64
    brightness: 40
    update_interval: 100ms
    lambda: |-
      it.rectangle(0, 0, 128, 64, Color(255, 255, 255));
```

---

## Configuration Options

| Option | Default | Description |
|---|---|---|
| `width` | `128` | Panel width in pixels (multiple of 16, `16..256`) |
| `height` | `64` | Panel height / scan rows (`16..128`) |
| `brightness` | `40` | Initial brightness (`0..100`%), CIE1931 11-bit scaled into `[15:5]` |
| `rgb_order` | `RGB` | Color channel order (`RGB`, `RBG`, `GRB`, `GBR`, `BRG`, `BGR`) |
| `register_profile` | `tc7559kb_64s` | `tc7559kb_64s` (`regtype6`, tuned for `TC7559KB`) or `dp32020b_64s` (`regtype2`) |
| `row_addr_type` | `2` | Shift-register row timing: `2` (A+B+C with 2-clk `C` setup/hold margin) or `1` (A+C) |
| `driver_mode` | `hybrid_dma` | `hybrid_dma` (GPIO Phase 1–3 init + I2S1 Frame-Burst DMA scan, default), `i2s_dma` (full I2S DMA), or `direct_gpio` (~4.4 MHz Core-1 GPIO) |
| `clock_speed` | `8000000` | I2S pixel clock in Hz (`4000000`, `5000000`, `6666667`, `8000000`, `10000000`) |
| `clock_phase` | `false` | `false` = standard rising `CLK` centered in stable data window; `true` = inverted `WS` clock |
| `invert_oe` | `false` | Invert `OE` (`GCLK`) output polarity if required by custom buffer hardware |
| `test_pattern` | `false` | Render built-in 1px white border + R/G/B/W test bars immediately at boot |
| `i2s_port` | `1` | ESP32 I2S peripheral (`1` default so `I2S0` stays free, or `0`) |
| `extra_row_cycles` | `1` | Extra post-upload free-run row scan cycles (`0..8`) |
| `update_interval` | `100ms` | How often ESPHome runs your `lambda:` / `pages:` |
| `rotation` | `0` | Standard ESPHome software rotation (`0`, `90`, `180`, `270`) |

### Default Pinout (Brian Lough's ESP32-Trinity)

All pin keys are optional and default to the ESP32-Trinity:

| Signal | YAML Key | Default GPIO |
|---|---|---:|
| `R1` / `G1` / `B1` | `r1_pin` / `g1_pin` / `b1_pin` | `25` / `26` / `27` |
| `R2` / `G2` / `B2` | `r2_pin` / `g2_pin` / `b2_pin` | `14` / `12` / `13` |
| `A` / `B` / `C` | `a_pin` / `b_pin` / `c_pin` | `23` / `19` / `5` |
| `D` / `E` *(held LOW)* | `d_pin` / `e_pin` | `17` / `18` |
| `LAT` / `OE` / `CLK` | `lat_pin` / `oe_pin` / `clk_pin` | `4` / `15` / `16` |

> **Runtime Methods (for lambdas / HA templates):**
> - `id(matrix_display).set_brightness(0..100)`
> - `id(matrix_display).set_enabled(true/false)`

---

## Troubleshooting

- **ESP32-Trinity `5V` level-shifter power:** By default, the ESP32-Trinity blocks USB-C `5V` from reaching the board's `5V` rail (which powers its onboard `74HCT245` level shifters). Either feed `5V` into the Trinity's barrel jack / screw terminals, or set the Trinity's **Diode Bypass** jumper when powering via USB-C.
- **Quick boot self-test:** Set `test_pattern: true` to draw a white border + R/G/B/W bars immediately at boot without waiting for Wi-Fi or lambdas.
- **Panel stays blank or shows shifted/noisy bits:** Ensure `clock_phase: false` (note: remove `clock_phase: true` if copied from older configs), try `driver_mode: hybrid_dma` (or `direct_gpio`), or test `clock_speed: 6666667`.
- **Colors swapped:** Change `rgb_order` (e.g. `BGR` or `RBG`).
- **Row glitches or ghosting:** Try `row_addr_type: 2` or `register_profile: dp32020b_64s`.
- **ESP32-Trinity strapping pin (`GPIO 12`):** On a bare ESP32 without a Trinity board, make sure nothing pulls `GPIO 12` high at boot (`MTDI` flash-voltage strapping pin).

---

## Credits & License

- FM6373 + TC7559KB protocol timing and register profiles ported from [`kingdo9/rpi-rgb-led-matrix_pwm_experiment`](https://github.com/kingdo9/rpi-rgb-led-matrix_pwm_experiment) (a fork of [`hzeller/rpi-rgb-led-matrix`](https://github.com/hzeller/rpi-rgb-led-matrix)).
- Classic ESP32 I2S parallel LCD DMA register setup inspired by [`mrcodetastic/ESP32-HUB75-MatrixPanel-DMA`](https://github.com/mrcodetastic/ESP32-HUB75-MatrixPanel-DMA).
- Licensed under **GPL-2.0-or-later**.
