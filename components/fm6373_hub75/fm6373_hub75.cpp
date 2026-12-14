#include "fm6373_hub75.h"
#include "fm6373_registers.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <type_traits>
#include <vector>

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <driver/gpio.h>
#include <esp_attr.h>
#include <esp_cpu.h>
#include <esp_heap_caps.h>
#include <esp_rom_gpio.h>
#include <esp_rom_sys.h>
#include <esp_timer.h>
#include <soc/dport_reg.h>
#include <soc/gpio_sig_map.h>
#include <soc/gpio_struct.h>
#include <soc/i2s_reg.h>
#include <soc/soc.h>

namespace esphome {
namespace fm6373_hub75 {

static const char *const TAG = "fm6373_hub75";

static inline __attribute__((always_inline)) void gpio_set(uint32_t mask) {
  GPIO.out_w1ts = mask;
}

static inline __attribute__((always_inline)) void gpio_clr(uint32_t mask) {
  GPIO.out_w1tc = mask;
}

static inline __attribute__((always_inline)) void gpio_write_masked(uint32_t value,
                                                                    uint32_t mask) {
  GPIO.out_w1ts = value & mask;
  GPIO.out_w1tc = (~value) & mask;
}

static inline __attribute__((always_inline)) void delay_nops_16() {
  asm volatile(
      "nop; nop; nop; nop; nop; nop; nop; nop;"
      "nop; nop; nop; nop; nop; nop; nop; nop;");
}

// Pack two chronological 16-bit I2S parallel samples (s_even followed by s_odd)
// into one 32-bit DMA word accounting for classic ESP32 I2S TX FIFO Mode 1 (idx ^ 1) ordering:
//   - low 16 bits  (buf16[2*m + 0]) = s_odd  (chronological sample 2*m + 1)
//   - high 16 bits (buf16[2*m + 1]) = s_even (chronological sample 2*m + 0)
static inline __attribute__((always_inline)) uint32_t pack_fifo_pair(uint16_t s_even,
                                                                     uint16_t s_odd) {
  return (static_cast<uint32_t>(s_even) << 16) | static_cast<uint32_t>(s_odd);
}

// Exact CIE1931 11-bit luminance scaling left-aligned into bits [15:5] (bits [4:0] = 0),
// matching hzeller / kingdo9 rpi-rgb-led-matrix (--led-pwm-bits=11).
static uint16_t cie1931_11bit_left_aligned(float norm, uint8_t brightness_pct) {
  if (norm <= 0.0f || brightness_pct == 0) return 0u;
  const float v = norm * static_cast<float>(brightness_pct);  // 0..100
  const float y = (v <= 8.0f) ? (v / 902.3f) : std::pow((v + 16.0f) / 116.0f, 3.0f);
  int val11 = static_cast<int>(std::lround(y * 2047.0f));
  if (val11 <= 0) val11 = 1;
  if (val11 > 2047) val11 = 2047;
  return static_cast<uint16_t>(val11) << 5;
}

static inline uint32_t pin_bit(int8_t pin) {
  return (pin >= 0 && pin < 32) ? (1u << static_cast<uint32_t>(pin)) : 0u;
}

static bool init_single_output_pin(int8_t pin, int level) {
  if (pin < 0) return true;
  if (pin >= 32) {
    ESP_LOGE(TAG, "GPIO %d must be in range 0..31 for HUB75 output", pin);
    return false;
  }
  const gpio_num_t g = static_cast<gpio_num_t>(pin);
  gpio_reset_pin(g);
  esp_rom_gpio_pad_select_gpio(pin);
  gpio_set_direction(g, GPIO_MODE_OUTPUT);
  gpio_set_drive_capability(g, GPIO_DRIVE_CAP_3);
  gpio_set_level(g, level);
  return true;
}

static const char *driver_mode_name(DriverMode mode) {
  switch (mode) {
    case DRIVER_MODE_I2S_DMA:
      return "i2s_dma";
    case DRIVER_MODE_HYBRID_DMA:
      return "hybrid_dma";
    case DRIVER_MODE_DIRECT_GPIO:
    default:
      return "direct_gpio";
  }
}

void FM6373Hub75Display::set_pins(int8_t r1, int8_t g1, int8_t b1,
                                  int8_t r2, int8_t g2, int8_t b2,
                                  int8_t a, int8_t b, int8_t c,
                                  int8_t d, int8_t e,
                                  int8_t lat, int8_t oe, int8_t clk) {
  this->pin_r1_ = r1;
  this->pin_g1_ = g1;
  this->pin_b1_ = b1;
  this->pin_r2_ = r2;
  this->pin_g2_ = g2;
  this->pin_b2_ = b2;
  this->pin_a_ = a;
  this->pin_b_ = b;
  this->pin_c_ = c;
  this->pin_d_ = d;
  this->pin_e_ = e;
  this->pin_lat_ = lat;
  this->pin_oe_ = oe;
  this->pin_clk_ = clk;
}

bool FM6373Hub75Display::init_gpio_pins_() {
  bool ok = true;
  ok &= init_single_output_pin(this->pin_r1_, 0);
  ok &= init_single_output_pin(this->pin_g1_, 0);
  ok &= init_single_output_pin(this->pin_b1_, 0);
  ok &= init_single_output_pin(this->pin_r2_, 0);
  ok &= init_single_output_pin(this->pin_g2_, 0);
  ok &= init_single_output_pin(this->pin_b2_, 0);
  ok &= init_single_output_pin(this->pin_a_, 0);
  ok &= init_single_output_pin(this->pin_b_, 0);
  ok &= init_single_output_pin(this->pin_c_, 0);
  ok &= init_single_output_pin(this->pin_d_, 0);
  ok &= init_single_output_pin(this->pin_e_, 0);
  ok &= init_single_output_pin(this->pin_lat_, 0);
  ok &= init_single_output_pin(this->pin_oe_, this->invert_oe_ ? 1 : 0);
  ok &= init_single_output_pin(this->pin_clk_, 0);

  // Populate 16-bit I2S data bus pin map matching BIT_* constants
  for (int i = 0; i < 16; ++i) this->bus_pins_[i] = -1;
  this->bus_pins_[0] = this->pin_r1_;
  this->bus_pins_[1] = this->pin_g1_;
  this->bus_pins_[2] = this->pin_b1_;
  this->bus_pins_[3] = this->pin_r2_;
  this->bus_pins_[4] = this->pin_g2_;
  this->bus_pins_[5] = this->pin_b2_;
  this->bus_pins_[6] = this->pin_a_;
  this->bus_pins_[7] = this->pin_b_;
  this->bus_pins_[8] = this->pin_c_;
  this->bus_pins_[9] = this->pin_d_;
  this->bus_pins_[10] = this->pin_e_;
  this->bus_pins_[11] = this->pin_lat_;
  this->bus_pins_[12] = this->pin_oe_;
  return ok;
}

void IRAM_ATTR FM6373Hub75Display::connect_i2s_pins_() {
  for (int i = 0; i < 16; ++i) {
    if (this->bus_pins_[i] >= 0) {
      esp_rom_gpio_connect_out_signal(this->bus_pins_[i], this->iomux_signal_base_ + i, false, false);
    }
  }
  if (this->pin_clk_ >= 0) {
    esp_rom_gpio_connect_out_signal(this->pin_clk_, this->iomux_clock_, this->clock_phase_, false);
  }
}

void IRAM_ATTR FM6373Hub75Display::disconnect_i2s_pins_to_gpio_idle_() {
  // Ensure GPIO.out latches sit at clean idle baseline before switching muxes
  gpio_clr(this->mask_rgb_ | this->mask_row_abc_ | this->mask_lat_ | this->mask_clk_);
  if (this->invert_oe_) {
    gpio_set(this->mask_oe_);
  } else {
    gpio_clr(this->mask_oe_);
  }
  if (this->pin_clk_ >= 0) {
    esp_rom_gpio_connect_out_signal(this->pin_clk_, SIG_GPIO_OUT_IDX, false, false);
  }
  for (int i = 0; i < 16; ++i) {
    if (this->bus_pins_[i] >= 0) {
      esp_rom_gpio_connect_out_signal(this->bus_pins_[i], SIG_GPIO_OUT_IDX, false, false);
    }
  }
}

void FM6373Hub75Display::rebuild_gamma_luts_(uint8_t brightness_pct) {
  if (brightness_pct > 100) brightness_pct = 100;
  if (this->lut_r32_[0] == nullptr || this->lut_g32_[0] == nullptr || this->lut_b32_[0] == nullptr) {
    return;
  }
  const uint8_t next_lut = this->active_lut_.load(std::memory_order_relaxed) ^ 1u;
  uint32_t *lr = this->lut_r32_[next_lut];
  uint32_t *lg = this->lut_g32_[next_lut];
  uint32_t *lb = this->lut_b32_[next_lut];

  if (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) {
    // 16 x uint32_t chronological MSB-first GPIO 0..31 masks per color level
    for (int i = 0; i < 32; ++i) {
      const uint16_t val16 = cie1931_11bit_left_aligned(static_cast<float>(i) / 31.0f, brightness_pct);
      for (int k = 0; k < 16; ++k) {
        const int bit = 15 - k;
        const bool on = ((val16 >> bit) & 1u) != 0;
        lr[i * 16 + k] = on ? this->mask_r_ : 0u;
        lb[i * 16 + k] = on ? this->mask_b_ : 0u;
      }
    }
    for (int i = 0; i < 64; ++i) {
      const uint16_t val16 = cie1931_11bit_left_aligned(static_cast<float>(i) / 63.0f, brightness_pct);
      for (int k = 0; k < 16; ++k) {
        const int bit = 15 - k;
        lg[i * 16 + k] = (((val16 >> bit) & 1u) != 0) ? this->mask_g_ : 0u;
      }
    }
  } else {
    // 8 x uint32_t I2S-FIFO-swapped 16-bit bus pairs per color level (MSB bit 15 -> LSB bit 0)
    for (int i = 0; i < 32; ++i) {
      const uint16_t val16 = cie1931_11bit_left_aligned(static_cast<float>(i) / 31.0f, brightness_pct);
      for (int m = 0; m < 8; ++m) {
        const uint16_t even_r = ((val16 >> (15 - (2 * m))) & 1u) ? this->bus_r_ : 0u;
        const uint16_t odd_r = ((val16 >> (15 - (2 * m + 1))) & 1u) ? this->bus_r_ : 0u;
        lr[i * 8 + m] = pack_fifo_pair(even_r, odd_r);

        const uint16_t even_b = ((val16 >> (15 - (2 * m))) & 1u) ? this->bus_b_ : 0u;
        const uint16_t odd_b = ((val16 >> (15 - (2 * m + 1))) & 1u) ? this->bus_b_ : 0u;
        lb[i * 8 + m] = pack_fifo_pair(even_b, odd_b);
      }
    }
    for (int i = 0; i < 64; ++i) {
      const uint16_t val16 = cie1931_11bit_left_aligned(static_cast<float>(i) / 63.0f, brightness_pct);
      for (int m = 0; m < 8; ++m) {
        const uint16_t even_g = ((val16 >> (15 - (2 * m))) & 1u) ? this->bus_g_ : 0u;
        const uint16_t odd_g = ((val16 >> (15 - (2 * m + 1))) & 1u) ? this->bus_g_ : 0u;
        lg[i * 8 + m] = pack_fifo_pair(even_g, odd_g);
      }
    }
  }

  this->active_lut_.store(next_lut, std::memory_order_release);
}

void FM6373Hub75Display::set_brightness(uint8_t brightness_pct) {
  if (brightness_pct > 100) brightness_pct = 100;
  this->brightness_pct_ = brightness_pct;
  this->rebuild_gamma_luts_(brightness_pct);
}

void FM6373Hub75Display::set_enabled(bool enabled) {
  const bool prev = this->enabled_.exchange(enabled, std::memory_order_acq_rel);
  if (enabled && !prev && this->refresh_task_ != nullptr &&
      !this->ota_paused_.load(std::memory_order_acquire)) {
    xTaskNotifyGive(this->refresh_task_);
  }
}

void FM6373Hub75Display::pause_for_ota() {
  this->ota_paused_.store(true, std::memory_order_release);
  if (this->refresh_task_ == nullptr || !this->running_.load(std::memory_order_acquire)) {
    return;
  }

  const int64_t t0_us = esp_timer_get_time();
  static constexpr int64_t TIMEOUT_US = 120000;  // 120 ms covers worst-case active frame + blank flush
  while (!this->refresh_parked_.load(std::memory_order_acquire)) {
    if ((esp_timer_get_time() - t0_us) >= TIMEOUT_US) {
      ESP_LOGW(TAG, "Timed out waiting for display refresh to park before OTA");
      return;
    }
    vTaskDelay(1);
  }
  const uint32_t elapsed_ms = static_cast<uint32_t>((esp_timer_get_time() - t0_us) / 1000);
  ESP_LOGI(TAG, "Display paused and blanked for OTA (%lu ms)", static_cast<unsigned long>(elapsed_ms));
}

void FM6373Hub75Display::resume_from_ota() {
  const bool was_paused = this->ota_paused_.exchange(false, std::memory_order_acq_rel);
  if (was_paused && this->refresh_task_ != nullptr &&
      this->enabled_.load(std::memory_order_acquire)) {
    ESP_LOGI(TAG, "Resuming display refresh after OTA abort/error");
    xTaskNotifyGive(this->refresh_task_);
  }
}

#ifdef USE_OTA_STATE_LISTENER
void FM6373Hub75Display::on_ota_global_state(ota::OTAState state, float progress,
                                             uint8_t error, ota::OTAComponent *comp) {
  if (state == ota::OTA_STARTED) {
    this->pause_for_ota();
  } else if (state == ota::OTA_ERROR || state == ota::OTA_ABORT) {
    this->resume_from_ota();
  }
}
#endif

void IRAM_ATTR FM6373Hub75Display::patch_head_reg3_(uint16_t wr, uint16_t wg, uint16_t wb) {
  if (this->head_32_ == nullptr || this->driver_mode_ != DRIVER_MODE_I2S_DMA) return;
  uint16_t *head16 = reinterpret_cast<uint16_t *>(this->head_32_);
  const int reg_clks = static_cast<int>(this->chips_) * 16;
  int rem = reg_clks;
  uint32_t pos = this->reg3_sample_offset_;

  for (int chip = 0; chip < this->chips_; ++chip) {
    for (int bit = 15; bit >= 0; --bit) {
      uint16_t w = this->oe_off_bit_;
      if (rem <= 5) w |= BIT_LAT;
      if ((wr >> bit) & 1u) w |= this->bus_r_;
      if ((wg >> bit) & 1u) w |= this->bus_g_;
      if ((wb >> bit) & 1u) w |= this->bus_b_;
      head16[pos ^ 1u] = w;
      ++pos;
      --rem;
    }
  }
}

bool FM6373Hub75Display::build_waveforms_() {
  const bool type2 = (this->row_addr_type_ == 2);
  const int height = this->height_;
  const int chips = this->chips_;
  const int regular_oe_arm =
      type2 ? (ADVANCE_PHASE + TYPE2_B_PULSE_START - (OE_CLKS - 1)) : 0;

  this->upload_chips_total_ = static_cast<uint32_t>(height) * CHANNELS_PER_CHIP * chips;
  this->upload_words32_ = this->upload_chips_total_ * 8u;

  // ---------------------------------------------------------------------------
  // 1. Build Header Template (Phases 1..3 for i2s_dma, or Phase 3 for hybrid_dma)
  // ---------------------------------------------------------------------------
  if (this->driver_mode_ != DRIVER_MODE_DIRECT_GPIO) {
    std::vector<uint16_t> head_chron;
    if (this->driver_mode_ == DRIVER_MODE_I2S_DMA) {
      const uint32_t reg_block_len = static_cast<uint32_t>(chips) * 16u;
      const uint32_t raw_len = 31u + 5u * reg_block_len + FIRST_OE_CLKS;
      const uint32_t lead_pad = (16u - (raw_len % 16u)) % 16u;  // 5 blank clks -> 16-sample aligned
      head_chron.reserve(lead_pad + raw_len);

      // Leading all-zero blank clocks (LAT=0, OE=idle, A..E=0, RGB=0)
      for (uint32_t i = 0; i < lead_pad; ++i) {
        head_chron.push_back(this->oe_off_bit_);
      }

      // Phase 1: Pre-frame LAT bursts (3, 11, 14) each followed by 1 LAT=0 separator clock
      const int bursts[3] = {3, 11, 14};
      for (int b = 0; b < 3; ++b) {
        for (int i = 0; i < bursts[b]; ++i) {
          head_chron.push_back(static_cast<uint16_t>(BIT_LAT | this->oe_off_bit_));
        }
        head_chron.push_back(this->oe_off_bit_);
      }

      // Phase 2: 5 Register blocks (8 chips x 16 bits, MSB first, LAT=1 on last 5 clocks)
      auto append_fixed_reg = [&](uint16_t word) {
        int rem = static_cast<int>(reg_block_len);
        for (int c = 0; c < chips; ++c) {
          for (int bit = 15; bit >= 0; --bit) {
            uint16_t w = this->oe_off_bit_;
            if (rem <= 5) w |= BIT_LAT;
            if ((word >> bit) & 1u) w |= this->bus_rgb_;
            head_chron.push_back(w);
            --rem;
          }
        }
      };

      append_fixed_reg(FM6373_REG1_UNLOCK_A);
      append_fixed_reg(FM6373_REG2_UNLOCK_B);
      this->reg3_sample_offset_ = static_cast<uint32_t>(head_chron.size());
      append_fixed_reg(0x0000);  // Patched per-frame by patch_head_reg3_()
      append_fixed_reg(FM6373_REG4_LOCK_A);
      append_fixed_reg(FM6373_REG5_LOCK_B);

      // Phase 3: Standalone 12-clock initial OE burst
      for (int i = 0; i < FIRST_OE_CLKS; ++i) {
        head_chron.push_back(this->oe_on_bit_);
      }

      this->head_words32_ = static_cast<uint32_t>(head_chron.size() / 2);
      this->head_32_ = static_cast<uint32_t *>(
          heap_caps_malloc(this->head_words32_ * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
      if (this->head_32_ == nullptr) return false;

      for (uint32_t m = 0; m < this->head_words32_; ++m) {
        this->head_32_[m] = pack_fifo_pair(head_chron[2 * m], head_chron[2 * m + 1]);
      }
    } else {
      // hybrid_dma: Phases 1, 2, and 3 (including the 12-clock initial OE burst) are bit-banged
      // consecutively via GPIO with zero extra gap clocks; DMA begins directly on Phase 4 clock 0.
      this->head_words32_ = 0;
      this->head_32_ = nullptr;
    }
  }

  // ---------------------------------------------------------------------------
  // 2. Exact spwm-helpers.cc Scan State Simulator for Phases 4, 5, 6, 7
  // ---------------------------------------------------------------------------
  int scan_row = 0;
  int scan_phase = (regular_oe_arm + FIRST_OE_CLKS) % ROW_CLKS;
  bool wrapped_to_row_zero = false;
  int oe_remaining = 0;

  struct DualCtrl {
    uint16_t bus;
    uint32_t gpio;
  };

  auto step_scan_clock = [&](bool row_before_oe, bool allow_oe) -> DualCtrl {
    const int oe_arm = (!row_before_oe && type2) ? regular_oe_arm : 0;
    if (row_before_oe) {
      if (scan_phase == ADVANCE_PHASE) {
        wrapped_to_row_zero = false;
        if (++scan_row >= height) {
          scan_row = 0;
          wrapped_to_row_zero = true;
        }
      }
      if (allow_oe && scan_phase == oe_arm && oe_remaining == 0) {
        oe_remaining = OE_CLKS;
      }
    } else {
      if (allow_oe && scan_phase == oe_arm && oe_remaining == 0) {
        oe_remaining = OE_CLKS;
      }
      if (scan_phase == ADVANCE_PHASE) {
        wrapped_to_row_zero = false;
        if (++scan_row >= height) {
          scan_row = 0;
          wrapped_to_row_zero = true;
        }
      }
    }

    uint16_t bus_w = 0;
    uint32_t gpio_w = 0;
    if (scan_phase >= ADVANCE_PHASE) {
      const int bp = scan_phase - ADVANCE_PHASE;
      const bool in_a = (bp >= A_PULSE_START && bp < A_PULSE_END);
      // Assert C (TC7559KB DIN) 2 clocks before A rises and hold 2 clocks after A falls
      // (bp in [5, 11)) so DIN has >= 250 ns setup & hold across both A rising and falling edges
      // regardless of multi-chip 74HCT245 propagation skew.
      const bool in_c_window = (bp >= TYPE2_B_PULSE_START && bp < (A_PULSE_END + 2));
      if (wrapped_to_row_zero && in_c_window) {
        bus_w |= BIT_C;
        gpio_w |= this->mask_c_;
      }
      if (type2 && bp >= TYPE2_B_PULSE_START && bp < A_PULSE_END) {
        bus_w |= BIT_B;
        gpio_w |= this->mask_b_row_;
      }
      if (in_a) {
        bus_w |= BIT_A;
        gpio_w |= this->mask_a_;
      }
    }

    if (allow_oe && oe_remaining > 0) {
      bus_w |= this->oe_on_bit_;
      gpio_w |= this->gpio_oe_on_;
      --oe_remaining;
    } else {
      bus_w |= this->oe_off_bit_;
      gpio_w |= this->gpio_oe_off_;
    }

    if (++scan_phase >= ROW_CLKS) scan_phase = 0;
    return {bus_w, gpio_w};
  };

  auto step_drain_clock = [&]() -> DualCtrl {
    uint16_t bus_w = this->oe_off_bit_;
    uint32_t gpio_w = this->gpio_oe_off_;
    if (oe_remaining > 0) {
      bus_w = this->oe_on_bit_;
      gpio_w = this->gpio_oe_on_;
      --oe_remaining;
    }
    if (++scan_phase >= ROW_CLKS) scan_phase = 0;
    return {bus_w, gpio_w};
  };

  // Capture one full 64-row x 112-clock periodic control ring (7,168 clocks = 448 x 16-clock blocks)
  const uint32_t ring_len = static_cast<uint32_t>(height) * ROW_CLKS;
  const uint32_t upload_total_clks = this->upload_chips_total_ * 16u;

  if (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) {
    this->gpio_ctrl_ring_len_ = ring_len;
    this->gpio_ctrl_ring_ = static_cast<uint32_t *>(
        heap_caps_malloc(ring_len * sizeof(uint32_t), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (this->gpio_ctrl_ring_ == nullptr) return false;
    for (uint32_t i = 0; i < ring_len; ++i) {
      this->gpio_ctrl_ring_[i] = step_scan_clock(false, true).gpio;
    }
  } else {
    std::vector<uint16_t> ring_bus(ring_len);
    for (uint32_t i = 0; i < ring_len; ++i) {
      ring_bus[i] = step_scan_clock(false, true).bus;
    }
    this->ctrl_block_count_ = ring_len / 16u;  // 112 is 7*16, so ring_len is always divisible by 16
    this->ctrl_blocks_32_ = static_cast<uint32_t *>(
        heap_caps_malloc(this->ctrl_block_count_ * 8u * sizeof(uint32_t),
                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (this->ctrl_blocks_32_ == nullptr) return false;
    for (uint32_t m = 0; m < ring_len / 2u; ++m) {
      this->ctrl_blocks_32_[m] = pack_fifo_pair(ring_bus[2 * m], ring_bus[2 * m + 1]);
    }
  }

  // Advance simulator across the rest of Phase 4 so Phase 5/6/7 begin at the exact RPi scan state
  if (upload_total_clks >= ring_len) {
    for (uint32_t i = ring_len; i < upload_total_clks; ++i) {
      (void) step_scan_clock(false, true);
    }
  } else {
    // Small-panel edge case where upload_total_clks < ring_len: re-run from start to upload_total_clks
    scan_row = 0;
    scan_phase = (regular_oe_arm + FIRST_OE_CLKS) % ROW_CLKS;
    wrapped_to_row_zero = false;
    oe_remaining = 0;
    for (uint32_t i = 0; i < upload_total_clks; ++i) {
      (void) step_scan_clock(false, true);
    }
  }

  // ---------------------------------------------------------------------------
  // 3. Build Tail Template: Phase 5 (Drain) + Phase 6 (Free-Run) + Phase 7 (Align)
  // ---------------------------------------------------------------------------
  std::vector<uint16_t> tail_bus;
  std::vector<uint32_t> tail_gpio;
  const uint32_t est_tail = (static_cast<uint32_t>(this->extra_row_cycles_) + 1u) * ring_len + 32u;
  if (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) {
    tail_gpio.reserve(est_tail);
  } else {
    tail_bus.reserve(est_tail);
  }

  auto push_tail = [&](const DualCtrl &dc) {
    if (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) {
      tail_gpio.push_back(dc.gpio);
    } else {
      tail_bus.push_back(dc.bus);
    }
  };

  // Phase 5: Drain any in-flight upload OE burst
  while (oe_remaining > 0) {
    push_tail(step_drain_clock());
  }

  // Phase 6: Free-run hold scan (extra_row_cycles * height * 112 clocks) + drain
  const uint32_t hold_clks = static_cast<uint32_t>(this->extra_row_cycles_) * ring_len;
  for (uint32_t i = 0; i < hold_clks; ++i) {
    push_tail(step_scan_clock(false, true));
  }
  while (oe_remaining > 0) {
    push_tail(step_drain_clock());
  }

  // Phase 7: Align end-of-frame to 63 -> 0 row wrap + A_PULSE_END (9) completion clocks
  const int last_row = height - 1;
  const int max_align_clks = (height + 1) * ROW_CLKS;
  bool wrapped = false;
  int wrap_elapsed = -1;
  oe_remaining = 0;

  for (int c = 0; c < max_align_clks; ++c) {
    const int prev_row = scan_row;
    const bool allow_oe = !(type2 && wrapped);
    const DualCtrl dc = step_scan_clock(!type2, allow_oe);

    if (!wrapped && prev_row == last_row && scan_row == 0) {
      wrapped = true;
      wrap_elapsed = 0;
    }

    push_tail(dc);
    if (wrap_elapsed >= 0) ++wrap_elapsed;

    if (wrapped && wrap_elapsed >= (A_PULSE_END + 2) && oe_remaining == 0) {
      break;
    }
  }
  while (oe_remaining > 0) {
    push_tail(step_drain_clock());
  }

  if (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) {
    this->gpio_tail_len_ = static_cast<uint32_t>(tail_gpio.size());
    this->gpio_tail_ = static_cast<uint32_t *>(
        heap_caps_malloc(this->gpio_tail_len_ * sizeof(uint32_t),
                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (this->gpio_tail_ == nullptr) return false;
    memcpy(this->gpio_tail_, tail_gpio.data(), this->gpio_tail_len_ * sizeof(uint32_t));
  } else {
    // Append 2 (or 3 if odd) trailing all-zero blank samples (scan_phase = 105..107, strictly inside
    // the 96..111 blanking window) so A and C cleanly fall 1->0 on the I2S parallel latch before
    // tx_stop_en=1 freezes CLK for the 300 us inter-frame pause, aligned to a 2-sample (4-byte) DMA word.
    tail_bus.push_back(this->oe_off_bit_);
    tail_bus.push_back(this->oe_off_bit_);
    if ((tail_bus.size() & 1u) != 0u) {
      tail_bus.push_back(this->oe_off_bit_);
    }

    this->tail_words32_ = static_cast<uint32_t>(tail_bus.size() / 2u);
    this->tail_32_ = static_cast<uint32_t *>(
        heap_caps_malloc(this->tail_words32_ * sizeof(uint32_t),
                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (this->tail_32_ == nullptr) return false;
    for (uint32_t m = 0; m < this->tail_words32_; ++m) {
      this->tail_32_[m] = pack_fifo_pair(tail_bus[2 * m], tail_bus[2 * m + 1]);
    }
    this->total_words32_ = this->head_words32_ + this->upload_words32_ + this->tail_words32_;
  }

  return true;
}

bool FM6373Hub75Display::init_i2s_dma_() {
  // Allocate 6-slot DMA ring buffers (8 KB each = 48 KB) and 6 x 4 DMA descriptors in DMA SRAM
  for (uint32_t s = 0; s < DMA_RING_SLOTS; ++s) {
    this->dma_buf32_[s] = static_cast<uint32_t *>(
        heap_caps_calloc(DMA_HALF_WORDS32, sizeof(uint32_t), MALLOC_CAP_DMA | MALLOC_CAP_8BIT));
    this->desc_[s] = static_cast<lldesc_t *>(
        heap_caps_calloc(DESC_PER_HALF, sizeof(lldesc_t), MALLOC_CAP_DMA));
    if (this->dma_buf32_[s] == nullptr || this->desc_[s] == nullptr) {
      ESP_LOGE(TAG, "Failed to allocate I2S DMA buffers/descriptors");
      return false;
    }
  }

  if (this->i2s_port_ == 0) {
    DPORT_SET_PERI_REG_MASK(DPORT_PERIP_CLK_EN_REG, DPORT_I2S0_CLK_EN);
    DPORT_SET_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, DPORT_I2S0_RST);
    DPORT_CLEAR_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, DPORT_I2S0_RST);
    this->i2s_dev_ = &I2S0;
    this->iomux_clock_ = I2S0O_WS_OUT_IDX;
    this->iomux_signal_base_ = I2S0O_DATA_OUT8_IDX;
  } else {
    DPORT_SET_PERI_REG_MASK(DPORT_PERIP_CLK_EN_REG, DPORT_I2S1_CLK_EN);
    DPORT_SET_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, DPORT_I2S1_RST);
    DPORT_CLEAR_PERI_REG_MASK(DPORT_PERIP_RST_EN_REG, DPORT_I2S1_RST);
    this->i2s_dev_ = &I2S1;
    this->iomux_clock_ = I2S1O_WS_OUT_IDX;
    this->iomux_signal_base_ = I2S1O_DATA_OUT8_IDX;
  }

  i2s_dev_t *dev = this->i2s_dev_;

  // Classic ESP32 I2S 16-bit LCD Master TX register setup matching ESP32-HUB75-MatrixPanel-DMA:
  //   PLL_D2_CLK = 160 MHz, tx_bck_div_num = 2 -> f_ws = 40 MHz / clkm_div_num
  uint32_t clkm_div = 5;
  if (this->clock_speed_hz_ >= 10000000) {
    clkm_div = 4;  // 10.00 MHz
  } else if (this->clock_speed_hz_ >= 8000000) {
    clkm_div = 5;  //  8.00 MHz
  } else if (this->clock_speed_hz_ >= 6000000) {
    clkm_div = 6;  //  6.67 MHz
  } else if (this->clock_speed_hz_ >= 5000000) {
    clkm_div = 8;  //  5.00 MHz
  } else {
    clkm_div = 10;  // 4.00 MHz
  }
  this->actual_clk_hz_ = 40000000u / clkm_div;

  dev->out_link.stop = 1;
  dev->out_link.start = 0;
  dev->conf.tx_start = 0;
  dev->int_ena.val = 0;
  dev->int_clr.val = 0xFFFFFFFFu;

  dev->sample_rate_conf.val = 0;
  dev->sample_rate_conf.rx_bits_mod = 16;
  dev->sample_rate_conf.tx_bits_mod = 16;
  dev->sample_rate_conf.rx_bck_div_num = 2;
  dev->sample_rate_conf.tx_bck_div_num = 2;

  dev->clkm_conf.val = 0;
  dev->clkm_conf.clka_en = 0;
  dev->clkm_conf.clkm_div_a = 1;
  dev->clkm_conf.clkm_div_b = 0;
  dev->clkm_conf.clkm_div_num = clkm_div;

  // CRITICAL: lcd_tx_wrx2_en=0 and conf.val=0 (tx_right_first=0, tx_msb_right=0) are required
  // for 16-bit parallel width so 16-bit FIFO Mode 1 pairs cleanly with pack_fifo_pair() (idx ^ 1)!
  dev->conf2.val = 0;
  dev->conf2.lcd_en = 1;
  dev->conf2.lcd_tx_wrx2_en = 0;
  dev->conf2.lcd_tx_sdx2_en = 0;

  dev->conf.val = 0;

  dev->fifo_conf.val = 0;
  dev->fifo_conf.rx_data_num = 32;
  dev->fifo_conf.tx_data_num = 32;
  dev->fifo_conf.dscr_en = 1;
  dev->fifo_conf.tx_fifo_mod = 1;
  dev->fifo_conf.rx_fifo_mod_force_en = 1;
  dev->fifo_conf.tx_fifo_mod_force_en = 1;

  dev->conf_chan.val = 0;
  dev->conf_chan.tx_chan_mod = 1;
  dev->conf_chan.rx_chan_mod = 1;

  dev->conf.rx_fifo_reset = 1;
  dev->conf.rx_fifo_reset = 0;
  dev->conf.tx_fifo_reset = 1;
  dev->conf.tx_fifo_reset = 0;

  dev->lc_conf.in_rst = 1;
  dev->lc_conf.in_rst = 0;
  dev->lc_conf.out_rst = 1;
  dev->lc_conf.out_rst = 0;
  dev->lc_conf.ahbm_rst = 1;
  dev->lc_conf.ahbm_rst = 0;

  dev->in_link.val = 0;
  dev->out_link.val = 0;

  dev->conf.rx_reset = 1;
  dev->conf.tx_reset = 1;
  dev->conf.rx_reset = 0;
  dev->conf.tx_reset = 0;

  dev->conf1.val = 0;
  dev->conf1.tx_stop_en = 1;  // Freeze clock cleanly at end of each finite frame burst
  dev->timing.val = 0;

  if (this->driver_mode_ == DRIVER_MODE_I2S_DMA) {
    this->connect_i2s_pins_();
  }

  return true;
}

lldesc_t *IRAM_ATTR FM6373Hub75Display::configure_slot_descriptors_(uint8_t slot,
                                                                      uint32_t word_count32) {
  lldesc_t *d_arr = this->desc_[slot];
  uint8_t *base_buf = reinterpret_cast<uint8_t *>(this->dma_buf32_[slot]);
  uint32_t rem_bytes = word_count32 * sizeof(uint32_t);
  lldesc_t *tail_desc = &d_arr[0];

  for (uint32_t d = 0; d < DESC_PER_HALF; ++d) {
    const uint32_t chunk_bytes = (rem_bytes > DESC_BYTES) ? DESC_BYTES : rem_bytes;
    d_arr[d].size = DESC_BYTES;
    d_arr[d].length = chunk_bytes;
    d_arr[d].buf = base_buf + d * DESC_BYTES;
    d_arr[d].sosf = 0;
    d_arr[d].offset = 0;
    rem_bytes -= chunk_bytes;

    if (rem_bytes == 0) {
      d_arr[d].eof = 1;
      d_arr[d].qe.stqe_next = nullptr;
      d_arr[d].owner = 1;
      tail_desc = &d_arr[d];
      break;
    } else {
      d_arr[d].eof = 0;
      d_arr[d].qe.stqe_next = &d_arr[d + 1];
      d_arr[d].owner = 1;
    }
  }
  asm volatile("memw" ::: "memory");
  return tail_desc;
}

#if defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("O3")))
#endif
void IRAM_ATTR FM6373Hub75Display::fill_half_words32_(uint32_t *dst32,
                                                      uint32_t start_word32,
                                                      uint32_t word_count32,
                                                      bool blank_frame) {
  uint32_t pos32 = start_word32;
  uint32_t rem32 = word_count32;
  const uint32_t head_end32 = this->head_words32_;
  const uint32_t upload_end32 = head_end32 + this->upload_words32_;

  // 1. Pre-baked frame header (Phases 1..3) — inline word loop keeps hot path 100% in IRAM
  if (pos32 < head_end32 && rem32 > 0) {
    const uint32_t avail = head_end32 - pos32;
    const uint32_t n = (rem32 < avail) ? rem32 : avail;
    const uint32_t *src32 = this->head_32_ + pos32;
    for (uint32_t i = 0; i < n; ++i) {
      dst32[i] = src32[i];
    }
    dst32 += n;
    pos32 += n;
    rem32 -= n;
  }

  // 2. Branchless 16-clock (8-word32) unrolled Phase 4 pixel upload
  if (rem32 > 0 && pos32 < upload_end32) {
    const uint32_t u_word32 = pos32 - head_end32;
    const uint32_t avail_u = upload_end32 - pos32;
    const uint32_t n_words32 = (rem32 < avail_u) ? rem32 : avail_u;
    uint32_t chip_slot = u_word32 >> 3;
    const uint32_t n_chips = n_words32 >> 3;

    const uint16_t *fb =
        blank_frame ? nullptr : this->fb_[this->front_fb_.load(std::memory_order_acquire)];
    const uint8_t lut_idx = this->active_lut_.load(std::memory_order_acquire);
    const uint32_t *lut_r32 = this->lut_r32_[lut_idx];
    const uint32_t *lut_g32 = this->lut_g32_[lut_idx];
    const uint32_t *lut_b32 = this->lut_b32_[lut_idx];
    const uint32_t *ctrl_base = this->ctrl_blocks_32_;
    const uint32_t ctrl_blocks = this->ctrl_block_count_;
    const uint32_t chips = this->chips_;
    const uint32_t last_chip = chips - 1u;

    // In pack_fifo_pair(even, odd), chronological sample 15 (bit 0, odd) occupies low 16 bits [15:0]
    static constexpr uint32_t LAT_LAST_SAMPLE_32 = static_cast<uint32_t>(BIT_LAT);

    uint32_t ctrl_idx = chip_slot % ctrl_blocks;
    uint32_t chip_in_ch = chip_slot % chips;

    for (uint32_t c_iter = 0; c_iter < n_chips; ++c_iter) {
      const uint32_t *c = ctrl_base + (ctrl_idx << 3);
      if (++ctrl_idx == ctrl_blocks) ctrl_idx = 0;

      const uint32_t lat32 = (chip_in_ch == last_chip) ? LAT_LAST_SAMPLE_32 : 0u;
      if (++chip_in_ch == chips) chip_in_ch = 0;

      const uint16_t px = (fb != nullptr) ? fb[chip_slot] : 0u;
      ++chip_slot;

      if (px == 0u) {
        dst32[0] = c[0];
        dst32[1] = c[1];
        dst32[2] = c[2];
        dst32[3] = c[3];
        dst32[4] = c[4];
        dst32[5] = c[5];
        dst32[6] = c[6];
        dst32[7] = c[7] | lat32;
      } else {
        const uint32_t *rp = lut_r32 + ((px >> 11) << 3);
        const uint32_t *gp = lut_g32 + (((px >> 5) & 0x3Fu) << 3);
        const uint32_t *bp = lut_b32 + ((px & 0x1Fu) << 3);
        dst32[0] = c[0] | rp[0] | gp[0] | bp[0];
        dst32[1] = c[1] | rp[1] | gp[1] | bp[1];
        dst32[2] = c[2] | rp[2] | gp[2] | bp[2];
        dst32[3] = c[3] | rp[3] | gp[3] | bp[3];
        dst32[4] = c[4] | rp[4] | gp[4] | bp[4];
        dst32[5] = c[5] | rp[5] | gp[5] | bp[5];
        dst32[6] = c[6] | rp[6] | gp[6] | bp[6];
        dst32[7] = c[7] | rp[7] | gp[7] | bp[7] | lat32;
      }
      dst32 += 8;
    }

    pos32 += n_words32;
    rem32 -= n_words32;
  }

  // 3. Pre-baked post-upload tail (Phase 5 Drain + Phase 6 Free-Run + Phase 7 Align)
  if (rem32 > 0 && pos32 >= upload_end32) {
    const uint32_t t_word32 = pos32 - upload_end32;
    if (t_word32 < this->tail_words32_) {
      const uint32_t avail_t = this->tail_words32_ - t_word32;
      const uint32_t n = (rem32 < avail_t) ? rem32 : avail_t;
      const uint32_t *src32 = this->tail_32_ + t_word32;
      for (uint32_t i = 0; i < n; ++i) {
        dst32[i] = src32[i];
      }
    }
  }
}

void IRAM_ATTR FM6373Hub75Display::record_fill_time_(uint32_t fill_us) {
  this->fill_us_sum_.fetch_add(fill_us, std::memory_order_relaxed);
  this->fill_count_.fetch_add(1, std::memory_order_relaxed);
  uint32_t prev_max = this->fill_us_max_.load(std::memory_order_relaxed);
  while (fill_us > prev_max &&
         !this->fill_us_max_.compare_exchange_weak(prev_max, fill_us, std::memory_order_relaxed)) {
  }
}

void IRAM_ATTR FM6373Hub75Display::i2s_isr_trampoline_(void *arg) {
  static_cast<FM6373Hub75Display *>(arg)->handle_i2s_isr_();
}

void IRAM_ATTR FM6373Hub75Display::handle_i2s_isr_() {
  i2s_dev_t *dev = this->i2s_dev_;
  std::remove_cv_t<std::remove_reference_t<decltype(dev->int_st)>> st;
  st.val = dev->int_st.val;
  if (st.val == 0) return;
  dev->int_clr.val = st.val;

  bool wake = false;
  if (st.out_eof) {
    this->isr_eof_count_ = this->isr_eof_count_ + 1u;
    this->isr_half_done_count_ = this->isr_half_done_count_ + 1u;
    wake = true;
  }
  if (st.out_total_eof) {
    this->isr_frame_eof_ = true;
    wake = true;
  }

  if (wake && this->refresh_task_ != nullptr) {
    BaseType_t hp_woken = pdFALSE;
    vTaskNotifyGiveFromISR(this->refresh_task_, &hp_woken);
    if (hp_woken == pdTRUE) {
      portYIELD_FROM_ISR();
    }
  }
}

void IRAM_ATTR FM6373Hub75Display::park_refresh_task_() {
  (void) ulTaskNotifyTake(pdTRUE, 0);
  this->refresh_parked_.store(true, std::memory_order_release);
  while (this->running_.load(std::memory_order_acquire) &&
         (!this->enabled_.load(std::memory_order_acquire) ||
          this->ota_paused_.load(std::memory_order_acquire))) {
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
  }
  this->refresh_parked_.store(false, std::memory_order_release);
}

void IRAM_ATTR FM6373Hub75Display::refresh_task_loop_dma_() {
  // Allocate I2S interrupt directly on Core 1 so ISRs never preempt Wi-Fi/TCP on Core 0
  const int irq_source = (this->i2s_port_ == 0) ? ETS_I2S0_INTR_SOURCE : ETS_I2S1_INTR_SOURCE;
  esp_err_t err = esp_intr_alloc(irq_source, ESP_INTR_FLAG_IRAM | ESP_INTR_FLAG_LEVEL1,
                                 &FM6373Hub75Display::i2s_isr_trampoline_, this, &this->isr_handle_);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "esp_intr_alloc failed for I2S%u: %d", this->i2s_port_, err);
    return;
  }

  i2s_dev_t *dev = this->i2s_dev_;
  const uint32_t total_chunks =
      (this->total_words32_ + DMA_HALF_WORDS32 - 1u) / DMA_HALF_WORDS32;
  uint32_t idle_start_cycles = static_cast<uint32_t>(esp_cpu_get_cycle_count());
  static constexpr uint32_t CYCLES_PER_US = 240u;
  static constexpr uint32_t FRAME_END_SLEEP_CYCLES = FRAME_END_SLEEP_US * CYCLES_PER_US;
  bool panel_cleared = false;

  while (this->running_.load(std::memory_order_acquire)) {
    const bool want_off = !this->enabled_.load(std::memory_order_acquire) ||
                          this->ota_paused_.load(std::memory_order_acquire);
    if (want_off && panel_cleared) {
      this->disconnect_i2s_pins_to_gpio_idle_();
      this->park_refresh_task_();
      idle_start_cycles = static_cast<uint32_t>(esp_cpu_get_cycle_count()) - FRAME_END_SLEEP_CYCLES;
      continue;
    }
    const bool blank_frame = want_off;

    const uint32_t t_frame0_cycles = static_cast<uint32_t>(esp_cpu_get_cycle_count());

    // Tear-free front/back buffer swap at clean frame boundary
    if (this->swap_pending_.exchange(false, std::memory_order_acq_rel)) {
      const uint8_t new_front = this->front_fb_.load(std::memory_order_relaxed) ^ 1u;
      this->front_fb_.store(new_front, std::memory_order_release);
    }

    const uint16_t wr = this->reg_seq_r_[this->reg_seq_index_];
    const uint16_t wg = this->reg_seq_g_[this->reg_seq_index_];
    const uint16_t wb = this->reg_seq_b_[this->reg_seq_index_];
    this->reg_seq_index_ = (this->reg_seq_index_ + 1) % FM6373_REG_SEQ_LEN;

    if (this->driver_mode_ == DRIVER_MODE_I2S_DMA) {
      this->patch_head_reg3_(wr, wg, wb);
    }

    // Reset I2S TX + FIFO + DMA outlink state while HUB75 pins sit isolated at GPIO idle
    this->disconnect_i2s_pins_to_gpio_idle_();

    // Pre-fill initial 3 slots (1.54 ms lookahead at 8 MHz) concurrently during the 300 us idle gap.
    // Each slot ends with stqe_next = nullptr and is linked onto the prior slot only after filling,
    // so any Core 1 flash stall halts tx_stop_en=1 cleanly instead of wrapping over stale slots.
    uint32_t next_chunk_to_fill = 0;
    lldesc_t *prev_tail_desc = nullptr;
    for (uint8_t s = 0; s < DMA_PREFILL_SLOTS && next_chunk_to_fill < total_chunks; ++s) {
      const uint32_t start_w32 = next_chunk_to_fill * DMA_HALF_WORDS32;
      const uint32_t rem_w32 = this->total_words32_ - start_w32;
      const uint32_t count_w32 = (rem_w32 > DMA_HALF_WORDS32) ? DMA_HALF_WORDS32 : rem_w32;

      const uint32_t c0 = static_cast<uint32_t>(esp_cpu_get_cycle_count());
      this->fill_half_words32_(this->dma_buf32_[s], start_w32, count_w32, blank_frame);
      lldesc_t *tail_desc = this->configure_slot_descriptors_(s, count_w32);
      if (prev_tail_desc != nullptr) {
        prev_tail_desc->qe.stqe_next = &this->desc_[s][0];
        asm volatile("memw" ::: "memory");
      }
      prev_tail_desc = tail_desc;
      const uint32_t c1 = static_cast<uint32_t>(esp_cpu_get_cycle_count());
      this->record_fill_time_((c1 - c0) / CYCLES_PER_US);
      ++next_chunk_to_fill;
    }

    // Guarantee full >= 300 us quiet CLK=0 inter-frame pause since previous frame ended
    while ((static_cast<uint32_t>(esp_cpu_get_cycle_count()) - idle_start_cycles) <
           FRAME_END_SLEEP_CYCLES) {
      asm volatile("nop");
    }

    this->isr_half_done_count_ = 0;
    this->isr_frame_eof_ = false;
    asm volatile("memw" ::: "memory");
    (void) ulTaskNotifyTake(pdTRUE, 0);

    dev->conf.tx_start = 0;
    dev->out_link.stop = 1;
    dev->out_link.start = 0;

    dev->conf.tx_reset = 1;
    dev->conf.tx_reset = 0;
    dev->conf.tx_fifo_reset = 1;
    dev->conf.tx_fifo_reset = 0;
    dev->lc_conf.out_rst = 1;
    dev->lc_conf.out_rst = 0;
    dev->lc_conf.ahbm_fifo_rst = 1;
    dev->lc_conf.ahbm_fifo_rst = 0;
    dev->lc_conf.ahbm_rst = 1;
    dev->lc_conf.ahbm_rst = 0;

    dev->int_clr.val = 0xFFFFFFFFu;
    dev->int_ena.out_eof = 1;
    dev->int_ena.out_total_eof = 1;

    dev->lc_conf.val = I2S_OUT_DATA_BURST_EN | I2S_OUTDSCR_BURST_EN;
    dev->out_link.addr = reinterpret_cast<uint32_t>(&this->desc_[0][0]) & 0xFFFFFu;
    dev->out_link.stop = 0;
    dev->out_link.start = 1;
    esp_rom_delay_us(2);  // Allow DMA burst to prime the TX FIFO before enabling TX clock

    // Disable Core 1 interrupts across the ~120 us Phase 1..3 GPIO bit-bang + I2S handoff
    // so SysTick/IPC never stretches a LAT/register/OE clock pulse or delays tx_start
    portENTER_CRITICAL(&this->gpio_init_mux_);
    if (this->driver_mode_ == DRIVER_MODE_HYBRID_DMA) {
      this->gpio_send_lat_pulses_(3);
      this->gpio_send_lat_pulses_(11);
      this->gpio_send_lat_pulses_(14);
      this->gpio_send_register_fixed_(FM6373_REG1_UNLOCK_A);
      this->gpio_send_register_fixed_(FM6373_REG2_UNLOCK_B);
      this->gpio_send_register_rgb_(wr, wg, wb);
      this->gpio_send_register_fixed_(FM6373_REG4_LOCK_A);
      this->gpio_send_register_fixed_(FM6373_REG5_LOCK_B);

      // Phase 3: Standalone 12-clock initial OE burst with RGB=0, LAT=0, A/B/C=0
      gpio_clr(this->mask_row_abc_ | this->mask_rgb_ | this->mask_lat_ | this->mask_clk_);
      gpio_write_masked(this->gpio_oe_on_, this->mask_oe_);
      delay_nops_16();
      for (int i = 0; i < FIRST_OE_CLKS; ++i) {
        gpio_set(this->mask_clk_);
        delay_nops_16();
        gpio_clr(this->mask_clk_);
        delay_nops_16();
      }
      gpio_write_masked(this->gpio_oe_off_, this->mask_oe_);
      delay_nops_16();
    }

    this->connect_i2s_pins_();
    dev->conf.tx_start = 1;
    portEXIT_CRITICAL(&this->gpio_init_mux_);

    // Keep all 6 ring slots (3.07 ms lookahead at 8 MHz) topped up ahead of hardware DMA
    uint32_t chunks_completed = 0;
    bool frame_underran = false;
    while (true) {
      // Read total_eof before half_done_count_ (matching ISR write order)
      const bool total_eof = this->isr_frame_eof_;
      asm volatile("" ::: "memory");
      const uint32_t done = this->isr_half_done_count_;

      if (done > chunks_completed) {
        if (done >= next_chunk_to_fill && next_chunk_to_fill < total_chunks) {
          this->underrun_count_.fetch_add(1, std::memory_order_relaxed);
          frame_underran = true;
        }
        chunks_completed = done;
      }

      if (total_eof) {
        if (chunks_completed < total_chunks) {
          this->underrun_count_.fetch_add(1, std::memory_order_relaxed);
          frame_underran = true;
        }
        break;
      }

      while (next_chunk_to_fill < total_chunks &&
             (next_chunk_to_fill - chunks_completed) < DMA_RING_SLOTS) {
        if (this->isr_frame_eof_) {
          break;
        }
        const uint8_t target_slot = static_cast<uint8_t>(next_chunk_to_fill % DMA_RING_SLOTS);
        const uint32_t start_w32 = next_chunk_to_fill * DMA_HALF_WORDS32;
        const uint32_t rem_w32 = this->total_words32_ - start_w32;
        const uint32_t count_w32 = (rem_w32 > DMA_HALF_WORDS32) ? DMA_HALF_WORDS32 : rem_w32;

        const uint32_t c0 = static_cast<uint32_t>(esp_cpu_get_cycle_count());
        this->fill_half_words32_(this->dma_buf32_[target_slot], start_w32, count_w32, blank_frame);
        lldesc_t *tail_desc = this->configure_slot_descriptors_(target_slot, count_w32);
        if (prev_tail_desc != nullptr) {
          prev_tail_desc->qe.stqe_next = &this->desc_[target_slot][0];
          asm volatile("memw" ::: "memory");
        }
        prev_tail_desc = tail_desc;
        const uint32_t c1 = static_cast<uint32_t>(esp_cpu_get_cycle_count());
        this->record_fill_time_((c1 - c0) / CYCLES_PER_US);
        ++next_chunk_to_fill;
      }

      if (this->isr_frame_eof_) {
        asm volatile("" ::: "memory");
        if (this->isr_half_done_count_ < total_chunks) {
          this->underrun_count_.fetch_add(1, std::memory_order_relaxed);
          frame_underran = true;
        }
        break;
      }
      if (chunks_completed >= total_chunks) {
        break;
      }

      if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(50)) == 0) {
        this->underrun_count_.fetch_add(1, std::memory_order_relaxed);
        frame_underran = true;
        break;
      }
    }

    // Wait for the 64-word I2S TX FIFO (~128 samples = ~16 us at 8 MHz) to finish shifting out
    // onto the physical pins before tx_stop_en=1 halts the clock (prevents chopping final A+C wrap!)
    const uint32_t drain0 = static_cast<uint32_t>(esp_cpu_get_cycle_count());
    while (!dev->state.tx_idle &&
           (static_cast<uint32_t>(esp_cpu_get_cycle_count()) - drain0) < (100u * CYCLES_PER_US)) {
      asm volatile("nop");
    }

    dev->int_ena.val = 0;
    dev->conf.tx_start = 0;
    dev->out_link.stop = 1;

    // Return all HUB75 pins to clean GPIO LOW idle and begin timing the 300 us inter-frame pause
    this->disconnect_i2s_pins_to_gpio_idle_();
    idle_start_cycles = static_cast<uint32_t>(esp_cpu_get_cycle_count());
    panel_cleared = blank_frame && !frame_underran;

    const uint32_t frame_us =
        (idle_start_cycles - t_frame0_cycles) / CYCLES_PER_US;
    this->last_frame_us_.store(frame_us, std::memory_order_relaxed);
    this->frame_count_.fetch_add(1, std::memory_order_relaxed);
  }

  dev->int_ena.val = 0;
  dev->conf.tx_start = 0;
  dev->out_link.stop = 1;
  this->disconnect_i2s_pins_to_gpio_idle_();
  if (this->isr_handle_ != nullptr) {
    esp_intr_free(this->isr_handle_);
    this->isr_handle_ = nullptr;
  }
}

// -----------------------------------------------------------------------------
// Direct-GPIO Init & Fast Unrolled Fallback Primitives
// -----------------------------------------------------------------------------

void IRAM_ATTR FM6373Hub75Display::gpio_send_lat_pulses_(int pulses) {
  const uint32_t clk = this->mask_clk_;
  const uint32_t lat = this->mask_lat_;

  gpio_clr(this->mask_rgb_ | lat | clk);
  delay_nops_16();
  gpio_set(lat);
  delay_nops_16();

  for (int i = 0; i < pulses; ++i) {
    gpio_set(clk);
    delay_nops_16();
    gpio_clr(clk);
    delay_nops_16();
  }

  gpio_clr(lat);
  delay_nops_16();
  // spwm_send_lat_pulses() line 1289: leaves CLK=1 with LAT=0 until next step clears it
  gpio_set(clk);
  delay_nops_16();
  gpio_clr(this->mask_row_abc_);
}

void IRAM_ATTR FM6373Hub75Display::gpio_send_register_fixed_(uint16_t word) {
  const uint32_t clk = this->mask_clk_;
  const uint32_t lat = this->mask_lat_;
  const uint32_t rgb_mask = this->mask_rgb_;

  gpio_clr(lat | clk | rgb_mask);
  delay_nops_16();

  const int total_clks = this->chips_ * 16;
  int remaining = total_clks;
  for (int chip = 0; chip < this->chips_; ++chip) {
    for (int bit = 15; bit >= 0; --bit) {
      if (remaining == 5) gpio_set(lat);
      const uint32_t data = ((word >> bit) & 1u) ? rgb_mask : 0u;
      gpio_write_masked(data, rgb_mask);
      delay_nops_16();
      gpio_set(clk);
      delay_nops_16();
      gpio_clr(clk);
      delay_nops_16();
      --remaining;
    }
  }

  gpio_clr(lat | rgb_mask | this->mask_row_abc_);
}

void IRAM_ATTR FM6373Hub75Display::gpio_send_register_rgb_(uint16_t wr, uint16_t wg, uint16_t wb) {
  const uint32_t clk = this->mask_clk_;
  const uint32_t lat = this->mask_lat_;
  const uint32_t rgb_mask = this->mask_rgb_;
  const uint32_t mr = this->mask_r_;
  const uint32_t mg = this->mask_g_;
  const uint32_t mb = this->mask_b_;

  gpio_clr(lat | clk | rgb_mask);
  delay_nops_16();

  const int total_clks = this->chips_ * 16;
  int remaining = total_clks;
  for (int chip = 0; chip < this->chips_; ++chip) {
    for (int bit = 15; bit >= 0; --bit) {
      if (remaining == 5) gpio_set(lat);
      uint32_t data = 0;
      if ((wr >> bit) & 1u) data |= mr;
      if ((wg >> bit) & 1u) data |= mg;
      if ((wb >> bit) & 1u) data |= mb;
      gpio_write_masked(data, rgb_mask);
      delay_nops_16();
      gpio_set(clk);
      delay_nops_16();
      gpio_clr(clk);
      delay_nops_16();
      --remaining;
    }
  }

  gpio_clr(lat | rgb_mask | this->mask_row_abc_);
}

#if defined(__GNUC__) && !defined(__clang__)
__attribute__((optimize("O3")))
#endif
void IRAM_ATTR FM6373Hub75Display::emit_frame_direct_gpio_(bool blank_frame) {
  const uint32_t clk = this->mask_clk_;
  const uint32_t lat = this->mask_lat_;
  const uint32_t data_ctrl_all =
      this->mask_rgb_ | this->mask_row_abc_ | lat | this->mask_oe_;

  auto pulse_gpio_word = [&](uint32_t w) __attribute__((always_inline)) {
    GPIO.out_w1tc = data_ctrl_all & ~w;
    GPIO.out_w1ts = w;
    asm volatile("nop; nop; nop; nop; nop; nop; nop; nop;");
    GPIO.out_w1ts = clk;
    asm volatile("nop; nop; nop; nop; nop; nop; nop; nop; nop; nop; nop; nop;");
    GPIO.out_w1tc = clk;
  };

  // 1. Phases 1 & 2: LAT bursts + 5 registers
  gpio_clr(clk);
  gpio_write_masked(this->gpio_oe_off_, this->mask_oe_);
  this->gpio_send_lat_pulses_(3);
  this->gpio_send_lat_pulses_(11);
  this->gpio_send_lat_pulses_(14);
  this->gpio_send_register_fixed_(FM6373_REG1_UNLOCK_A);
  this->gpio_send_register_fixed_(FM6373_REG2_UNLOCK_B);
  this->gpio_send_register_rgb_(this->reg_seq_r_[this->reg_seq_index_],
                                this->reg_seq_g_[this->reg_seq_index_],
                                this->reg_seq_b_[this->reg_seq_index_]);
  this->reg_seq_index_ = (this->reg_seq_index_ + 1) % FM6373_REG_SEQ_LEN;
  this->gpio_send_register_fixed_(FM6373_REG4_LOCK_A);
  this->gpio_send_register_fixed_(FM6373_REG5_LOCK_B);

  // 2. Phase 3: Standalone 12-clock initial OE burst
  const uint32_t init_oe_w = this->gpio_oe_on_;
  for (int i = 0; i < FIRST_OE_CLKS; ++i) {
    pulse_gpio_word(init_oe_w);
  }

  // 3. Phase 4: Fast branchless table-driven upload (~4 MHz atomic GPIO.out_w1tc/w1ts)
  const uint16_t *fb =
      blank_frame ? nullptr : this->fb_[this->front_fb_.load(std::memory_order_acquire)];
  const uint8_t lut_idx = this->active_lut_.load(std::memory_order_acquire);
  const uint32_t *lut_r = this->lut_r32_[lut_idx];
  const uint32_t *lut_g = this->lut_g32_[lut_idx];
  const uint32_t *lut_b = this->lut_b32_[lut_idx];
  const uint32_t *ctrl_ring = this->gpio_ctrl_ring_;
  const uint32_t ring_len = this->gpio_ctrl_ring_len_;
  const uint32_t total_chips = this->upload_chips_total_;
  const uint32_t chips = this->chips_;
  const uint32_t last_chip = chips - 1u;

  uint32_t ring_pos = 0;
  uint32_t chip_in_ch = 0;

  for (uint32_t slot = 0; slot < total_chips; ++slot) {
    const uint32_t *c = ctrl_ring + ring_pos;
    ring_pos += 16u;
    if (ring_pos == ring_len) ring_pos = 0;

    const uint32_t lat_last = (chip_in_ch == last_chip) ? lat : 0u;
    if (++chip_in_ch == chips) chip_in_ch = 0;

    const uint16_t px = (fb != nullptr) ? fb[slot] : 0u;
    if (px == 0u) {
      for (int k = 0; k < 15; ++k) {
        pulse_gpio_word(c[k]);
      }
      pulse_gpio_word(c[15] | lat_last);
    } else {
      const uint32_t *rp = lut_r + ((px >> 11) << 4);
      const uint32_t *gp = lut_g + (((px >> 5) & 0x3Fu) << 4);
      const uint32_t *bp = lut_b + ((px & 0x1Fu) << 4);
      for (int k = 0; k < 15; ++k) {
        pulse_gpio_word(c[k] | rp[k] | gp[k] | bp[k]);
      }
      pulse_gpio_word(c[15] | rp[15] | gp[15] | bp[15] | lat_last);
    }
  }

  // 4. Phases 5..7: Pre-baked Drain + Free-Run + Row-0 Wrap Alignment
  const uint32_t *tail = this->gpio_tail_;
  const uint32_t tail_len = this->gpio_tail_len_;
  for (uint32_t i = 0; i < tail_len; ++i) {
    pulse_gpio_word(tail[i]);
  }

  // Return all lines to clean idle state (A=0, C=0, CLK=0, LAT=0, RGB=0, OE=idle)
  GPIO.out_w1tc = data_ctrl_all | clk;
  GPIO.out_w1ts = this->gpio_oe_off_;
}

void FM6373Hub75Display::refresh_task_loop_gpio_() {
  bool panel_cleared = false;
  while (this->running_.load(std::memory_order_acquire)) {
    const bool want_off = !this->enabled_.load(std::memory_order_acquire) ||
                          this->ota_paused_.load(std::memory_order_acquire);
    if (want_off && panel_cleared) {
      this->disconnect_i2s_pins_to_gpio_idle_();
      this->park_refresh_task_();
      continue;
    }
    const bool blank_frame = want_off;

    const int64_t t0 = esp_timer_get_time();
    if (this->swap_pending_.exchange(false, std::memory_order_acq_rel)) {
      const uint8_t new_front = this->front_fb_.load(std::memory_order_relaxed) ^ 1u;
      this->front_fb_.store(new_front, std::memory_order_release);
    }

    this->emit_frame_direct_gpio_(blank_frame);
    panel_cleared = blank_frame;
    const uint32_t frame_us = static_cast<uint32_t>(esp_timer_get_time() - t0);
    this->last_frame_us_.store(frame_us, std::memory_order_relaxed);
    this->frame_count_.fetch_add(1, std::memory_order_relaxed);

    // Yield 1 FreeRTOS tick between direct-GPIO frames so Core 1 loopTask & IDLE1 TWDT run cleanly.
    // Skip when blanking so pause_for_ota() finishes promptly on the next loop iteration.
    if (!blank_frame) {
      vTaskDelay(1);
    }
  }
}

void FM6373Hub75Display::refresh_task_trampoline_(void *arg) {
  auto *self = static_cast<FM6373Hub75Display *>(arg);
  if (self->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) {
    self->refresh_task_loop_gpio_();
  } else {
    self->refresh_task_loop_dma_();
  }
  vTaskDelete(nullptr);
}

// -----------------------------------------------------------------------------
// ESPHome DisplayBuffer Lifecycle & Drawing
// -----------------------------------------------------------------------------

void FM6373Hub75Display::draw_builtin_test_pattern_(uint8_t fb_idx) {
  if (this->fb_[fb_idx] == nullptr) return;
  const uint8_t saved_back = this->back_fb_;
  this->back_fb_ = fb_idx;

  const int w = this->width_;
  const int h = this->height_;
  this->fill(Color::BLACK);

  // 1px white outer border on all 4 edges
  this->rectangle(0, 0, w, h, Color(255, 255, 255));

  // 4 colored 4x4 corner markers (TL=Red, TR=Green, BL=Blue, BR=Yellow)
  this->filled_rectangle(2, 2, 4, 4, Color(255, 0, 0));
  this->filled_rectangle(w - 6, 2, 4, 4, Color(0, 255, 0));
  this->filled_rectangle(2, h - 6, 4, 4, Color(0, 0, 255));
  this->filled_rectangle(w - 6, h - 6, 4, 4, Color(255, 255, 0));

  // Solid R / G / B / W horizontal bars across the center
  const int bar_w = (w - 16) / 4;
  const int bar_y = h / 3;
  const int bar_h = std::max(6, h / 4);
  this->filled_rectangle(6, bar_y, bar_w - 2, bar_h, Color(255, 0, 0));
  this->filled_rectangle(6 + bar_w, bar_y, bar_w - 2, bar_h, Color(0, 255, 0));
  this->filled_rectangle(6 + 2 * bar_w, bar_y, bar_w - 2, bar_h, Color(0, 0, 255));
  this->filled_rectangle(6 + 3 * bar_w, bar_y, bar_w - 2, bar_h, Color(255, 255, 255));

  this->back_fb_ = saved_back;
}

void FM6373Hub75Display::setup() {
  ESP_LOGCONFIG(TAG, "Setting up FM6373 S-PWM HUB75 display (%ux%u, mode=%s)...",
                this->width_, this->height_, driver_mode_name(this->driver_mode_));

  this->chips_ = this->width_ / CHANNELS_PER_CHIP;
  this->oe_on_bit_ = this->invert_oe_ ? 0u : BIT_OE;
  this->oe_off_bit_ = this->invert_oe_ ? BIT_OE : 0u;

  // Map R/G/B logical channels onto both 16-bit I2S bus bits and native GPIO 0..31 masks (L3 broadcast)
  const uint16_t phys_bus_r = BIT_R1 | BIT_R2;
  const uint16_t phys_bus_g = BIT_G1 | BIT_G2;
  const uint16_t phys_bus_b = BIT_B1 | BIT_B2;
  const uint32_t phys_gpio_r = pin_bit(this->pin_r1_) | pin_bit(this->pin_r2_);
  const uint32_t phys_gpio_g = pin_bit(this->pin_g1_) | pin_bit(this->pin_g2_);
  const uint32_t phys_gpio_b = pin_bit(this->pin_b1_) | pin_bit(this->pin_b2_);

  switch (this->rgb_order_) {
    case RGB_ORDER_RGB:
      this->bus_r_ = phys_bus_r; this->bus_g_ = phys_bus_g; this->bus_b_ = phys_bus_b;
      this->mask_r_ = phys_gpio_r; this->mask_g_ = phys_gpio_g; this->mask_b_ = phys_gpio_b;
      break;
    case RGB_ORDER_RBG:
      this->bus_r_ = phys_bus_r; this->bus_g_ = phys_bus_b; this->bus_b_ = phys_bus_g;
      this->mask_r_ = phys_gpio_r; this->mask_g_ = phys_gpio_b; this->mask_b_ = phys_gpio_g;
      break;
    case RGB_ORDER_GRB:
      this->bus_r_ = phys_bus_g; this->bus_g_ = phys_bus_r; this->bus_b_ = phys_bus_b;
      this->mask_r_ = phys_gpio_g; this->mask_g_ = phys_gpio_r; this->mask_b_ = phys_gpio_b;
      break;
    case RGB_ORDER_GBR:
      this->bus_r_ = phys_bus_g; this->bus_g_ = phys_bus_b; this->bus_b_ = phys_bus_r;
      this->mask_r_ = phys_gpio_g; this->mask_g_ = phys_gpio_b; this->mask_b_ = phys_gpio_r;
      break;
    case RGB_ORDER_BRG:
      this->bus_r_ = phys_bus_b; this->bus_g_ = phys_bus_r; this->bus_b_ = phys_bus_g;
      this->mask_r_ = phys_gpio_b; this->mask_g_ = phys_gpio_r; this->mask_b_ = phys_gpio_g;
      break;
    case RGB_ORDER_BGR:
      this->bus_r_ = phys_bus_b; this->bus_g_ = phys_bus_g; this->bus_b_ = phys_bus_r;
      this->mask_r_ = phys_gpio_b; this->mask_g_ = phys_gpio_g; this->mask_b_ = phys_gpio_r;
      break;
  }
  this->bus_rgb_ = phys_bus_r | phys_bus_g | phys_bus_b;
  this->mask_rgb_ = phys_gpio_r | phys_gpio_g | phys_gpio_b;
  this->mask_a_ = pin_bit(this->pin_a_);
  this->mask_b_row_ = pin_bit(this->pin_b_);
  this->mask_c_ = pin_bit(this->pin_c_);
  this->mask_row_abc_ = this->mask_a_ | this->mask_b_row_ | this->mask_c_;
  this->mask_lat_ = pin_bit(this->pin_lat_);
  this->mask_oe_ = pin_bit(this->pin_oe_);
  this->mask_clk_ = pin_bit(this->pin_clk_);
  this->gpio_oe_on_ = this->invert_oe_ ? 0u : this->mask_oe_;
  this->gpio_oe_off_ = this->invert_oe_ ? this->mask_oe_ : 0u;

  if (this->profile_ == PROFILE_DP32020B_64S) {
    this->reg_seq_r_ = FM6373_DP32020B_64S_R;
    this->reg_seq_g_ = FM6373_DP32020B_64S_G;
    this->reg_seq_b_ = FM6373_DP32020B_64S_B;
  } else {
    this->reg_seq_r_ = FM6373_TC7559KB_64S_R;
    this->reg_seq_g_ = FM6373_TC7559KB_64S_G;
    this->reg_seq_b_ = FM6373_TC7559KB_64S_B;
  }

  // Allocate double-buffered RGB565 framebuffers (32 KB) and double-buffered CIE1931 LUTs (8 or 16 KB)
  const size_t fb_bytes = static_cast<size_t>(this->width_) * this->height_ * sizeof(uint16_t);
  const size_t lut_words_per_level = (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) ? 16u : 8u;
  for (int i = 0; i < 2; ++i) {
    this->fb_[i] = static_cast<uint16_t *>(
        heap_caps_calloc(1, fb_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    this->lut_r32_[i] = static_cast<uint32_t *>(
        heap_caps_calloc(32 * lut_words_per_level, sizeof(uint32_t),
                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    this->lut_g32_[i] = static_cast<uint32_t *>(
        heap_caps_calloc(64 * lut_words_per_level, sizeof(uint32_t),
                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    this->lut_b32_[i] = static_cast<uint32_t *>(
        heap_caps_calloc(32 * lut_words_per_level, sizeof(uint32_t),
                         MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    if (this->fb_[i] == nullptr || this->lut_r32_[i] == nullptr ||
        this->lut_g32_[i] == nullptr || this->lut_b32_[i] == nullptr) {
      ESP_LOGE(TAG, "Failed to allocate internal RAM for framebuffers/LUTs");
      this->mark_failed();
      return;
    }
  }
  this->front_fb_.store(0, std::memory_order_relaxed);
  this->back_fb_ = 1;

  this->rebuild_gamma_luts_(this->brightness_pct_);

  if (!this->init_gpio_pins_()) {
    this->mark_failed();
    return;
  }

  if (!this->build_waveforms_()) {
    ESP_LOGE(TAG, "Failed to allocate precomputed FM6373 waveform tables");
    this->mark_failed();
    return;
  }

  if (this->driver_mode_ != DRIVER_MODE_DIRECT_GPIO) {
    if (!this->init_i2s_dma_()) {
      this->mark_failed();
      return;
    }
  }

  if (this->test_pattern_) {
    this->draw_builtin_test_pattern_(0);
    this->draw_builtin_test_pattern_(1);
  }

  this->running_.store(true, std::memory_order_release);

  // Pin refresh task to Core 1 (priority 21 for hard-real-time DMA ring refill, 2 for direct_gpio)
  const UBaseType_t prio = (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) ? 2 : 21;
  BaseType_t ok = xTaskCreatePinnedToCore(
      &FM6373Hub75Display::refresh_task_trampoline_,
      "fm6373_drv",
      4096,
      this,
      prio,
      &this->refresh_task_,
      1);
  if (ok != pdPASS) {
    ESP_LOGE(TAG, "Failed to start FM6373 refresh task");
    this->mark_failed();
    return;
  }
#ifdef USE_OTA_STATE_LISTENER
  ota::get_global_ota_callback()->add_global_state_listener(this);
#endif
}

void FM6373Hub75Display::stop_refresh_task_() {
  this->running_.store(false, std::memory_order_release);
  if (this->refresh_task_ != nullptr) {
    xTaskNotifyGive(this->refresh_task_);
    vTaskDelay(pdMS_TO_TICKS(60));
    this->refresh_task_ = nullptr;
  }
  this->disconnect_i2s_pins_to_gpio_idle_();
}

void FM6373Hub75Display::on_shutdown() {
  this->stop_refresh_task_();
}

void FM6373Hub75Display::fill(Color color) {
  if (this->fb_[this->back_fb_] == nullptr) return;
  const uint16_t c565 =
      (static_cast<uint16_t>(color.r & 0xF8u) << 8) |
      (static_cast<uint16_t>(color.g & 0xFCu) << 3) |
      (static_cast<uint16_t>(color.b) >> 3);
  uint16_t *dst = this->fb_[this->back_fb_];
  const size_t count = static_cast<size_t>(this->width_) * this->height_;
  if (c565 == 0) {
    memset(dst, 0, count * sizeof(uint16_t));
  } else {
    for (size_t i = 0; i < count; ++i) {
      dst[i] = c565;
    }
  }
}

void FM6373Hub75Display::draw_absolute_pixel_internal(int x, int y, Color color) {
  if (x < 0 || x >= this->width_ || y < 0 || y >= this->height_) return;
  if (this->fb_[this->back_fb_] == nullptr) return;

  const uint16_t c565 =
      (static_cast<uint16_t>(color.r & 0xF8u) << 8) |
      (static_cast<uint16_t>(color.g & 0xFCu) << 3) |
      (static_cast<uint16_t>(color.b) >> 3);

  // Store directly in Phase 4 upload order: (row = y, ch = x & 15, chip = x >> 4)
  const uint32_t slot =
      static_cast<uint32_t>(y) * this->width_ +
      static_cast<uint32_t>(x & 0x0F) * this->chips_ +
      static_cast<uint32_t>(x >> 4);
  this->fb_[this->back_fb_][slot] = c565;
}

void FM6373Hub75Display::update() {
  if (this->ota_paused_.load(std::memory_order_acquire)) {
    return;
  }

  if (this->refresh_parked_.load(std::memory_order_acquire)) {
    // Refresh task is parked (display disabled), so consume any unconsumed swap flag without spinning
    this->swap_pending_.store(false, std::memory_order_release);
  } else {
    uint32_t spins = 0;
    while (this->swap_pending_.load(std::memory_order_acquire) && spins < 10) {
      vTaskDelay(1);
      ++spins;
    }
  }

  const uint8_t front = this->front_fb_.load(std::memory_order_acquire);
  this->back_fb_ = front ^ 1u;

  if (!this->auto_clear_enabled_ && this->fb_[front] != nullptr &&
      this->fb_[this->back_fb_] != nullptr) {
    memcpy(this->fb_[this->back_fb_], this->fb_[front],
           static_cast<size_t>(this->width_) * this->height_ * sizeof(uint16_t));
  }

  if (this->test_pattern_) {
    this->draw_builtin_test_pattern_(this->back_fb_);
  } else {
    this->do_update_();
  }

  this->swap_pending_.store(true, std::memory_order_release);
}

void FM6373Hub75Display::loop() {
  const uint32_t now_ms = millis();
  const uint32_t elapsed_ms = now_ms - this->last_diag_log_ms_;
  if (elapsed_ms >= 5000) {
    this->last_diag_log_ms_ = now_ms;
    const uint32_t frames = this->frame_count_.load(std::memory_order_relaxed);
    const uint32_t delta_frames = frames - this->last_diag_frames_;
    this->last_diag_frames_ = frames;
    const float fps = elapsed_ms > 0 ? (1000.0f * static_cast<float>(delta_frames) / elapsed_ms) : 0.0f;

    const uint8_t front = this->front_fb_.load(std::memory_order_acquire);
    uint32_t nonzero_px = 0;
    if (this->fb_[front] != nullptr) {
      const size_t total = static_cast<size_t>(this->width_) * this->height_;
      for (size_t i = 0; i < total; ++i) {
        if (this->fb_[front][i] != 0) ++nonzero_px;
      }
    }

    const uint32_t frame_us = this->last_frame_us_.load(std::memory_order_relaxed);
    const size_t free_ram = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);

    if (this->refresh_parked_.load(std::memory_order_relaxed)) {
      const char *reason = this->ota_paused_.load(std::memory_order_relaxed) ? "ota_paused" : "disabled";
      ESP_LOGI(TAG,
               "FM6373[%s]: IDLE (%s) frames=%lu underruns=%lu nonzero_px=%lu fb=%u free_ram=%uB",
               driver_mode_name(this->driver_mode_), reason,
               static_cast<unsigned long>(frames),
               static_cast<unsigned long>(this->underrun_count_.load(std::memory_order_relaxed)),
               static_cast<unsigned long>(nonzero_px), front,
               static_cast<unsigned>(free_ram));
    } else if (this->driver_mode_ == DRIVER_MODE_DIRECT_GPIO) {
      const uint32_t clk_khz = frame_us > 0 ? (144024000u / frame_us) : 0;
      ESP_LOGI(TAG,
               "FM6373[direct_gpio]: frames=%lu (%.1f fps) frame_us=%lu (~%lu kHz) nonzero_px=%lu fb=%u free_ram=%uB",
               static_cast<unsigned long>(frames), fps,
               static_cast<unsigned long>(frame_us),
               static_cast<unsigned long>(clk_khz),
               static_cast<unsigned long>(nonzero_px), front,
               static_cast<unsigned>(free_ram));
    } else {
      const uint32_t f_sum = this->fill_us_sum_.exchange(0, std::memory_order_relaxed);
      const uint32_t f_cnt = this->fill_count_.exchange(0, std::memory_order_relaxed);
      const uint32_t f_max = this->fill_us_max_.exchange(0, std::memory_order_relaxed);
      const uint32_t f_avg = f_cnt > 0 ? (f_sum / f_cnt) : 0;
      ESP_LOGI(TAG,
               "FM6373[%s %u.%02uMHz]: frames=%lu (%.1f fps) isr=%lu underruns=%lu fill_us(avg=%lu max=%lu) nonzero_px=%lu fb=%u free_ram=%uB",
               driver_mode_name(this->driver_mode_),
               static_cast<unsigned>(this->actual_clk_hz_ / 1000000u),
               static_cast<unsigned>((this->actual_clk_hz_ % 1000000u) / 10000u),
               static_cast<unsigned long>(frames), fps,
               static_cast<unsigned long>(this->isr_eof_count_),
               static_cast<unsigned long>(this->underrun_count_.load(std::memory_order_relaxed)),
               static_cast<unsigned long>(f_avg),
               static_cast<unsigned long>(f_max),
               static_cast<unsigned long>(nonzero_px), front,
               static_cast<unsigned>(free_ram));
    }
  }
}

void FM6373Hub75Display::dump_config() {
  LOG_DISPLAY("", "FM6373 S-PWM HUB75 (64S Serial Frame-Burst Driver)", this);
  ESP_LOGCONFIG(TAG, "  Mode: %s | Dimensions: %ux%u (%u chips)",
                driver_mode_name(this->driver_mode_), this->width_, this->height_, this->chips_);
  ESP_LOGCONFIG(TAG, "  Profile: %s | Row Addr Type: %u | Extra Row Cycles: %u",
                this->profile_ == PROFILE_DP32020B_64S ? "dp32020b_64s" : "tc7559kb_64s",
                this->row_addr_type_, this->extra_row_cycles_);
  if (this->driver_mode_ != DRIVER_MODE_DIRECT_GPIO) {
    ESP_LOGCONFIG(TAG, "  I2S%u Clock: %u Hz (requested %u Hz) | Clock Phase Invert: %s | Invert OE: %s",
                  this->i2s_port_, static_cast<unsigned>(this->actual_clk_hz_),
                  static_cast<unsigned>(this->clock_speed_hz_),
                  this->clock_phase_ ? "YES" : "NO",
                  this->invert_oe_ ? "YES" : "NO");
    ESP_LOGCONFIG(TAG, "  Frame Clocks: %lu (head=%lu upload=%lu tail=%lu) + %u us idle",
                  static_cast<unsigned long>(this->total_words32_ * 2u),
                  static_cast<unsigned long>(this->head_words32_ * 2u),
                  static_cast<unsigned long>(this->upload_words32_ * 2u),
                  static_cast<unsigned long>(this->tail_words32_ * 2u),
                  static_cast<unsigned>(FRAME_END_SLEEP_US));
  } else {
    ESP_LOGCONFIG(TAG, "  Direct-GPIO Mode | Invert OE: %s | Brightness: %u%%",
                  this->invert_oe_ ? "YES" : "NO", this->brightness_pct_);
  }
  ESP_LOGCONFIG(TAG, "  Test Pattern: %s | Brightness: %u%%",
                this->test_pattern_ ? "ENABLED" : "NO", this->brightness_pct_);
#ifdef USE_OTA_STATE_LISTENER
  ESP_LOGCONFIG(TAG, "  Auto-Pause on OTA: ENABLED");
#else
  ESP_LOGCONFIG(TAG, "  Auto-Pause on OTA: NO (ota component not present)");
#endif
  ESP_LOGCONFIG(TAG, "  Pins R1=%d G1=%d B1=%d R2=%d G2=%d B2=%d",
                this->pin_r1_, this->pin_g1_, this->pin_b1_,
                this->pin_r2_, this->pin_g2_, this->pin_b2_);
  ESP_LOGCONFIG(TAG, "  Pins A=%d B=%d C=%d D=%d E=%d LAT=%d OE=%d CLK=%d",
                this->pin_a_, this->pin_b_, this->pin_c_, this->pin_d_, this->pin_e_,
                this->pin_lat_, this->pin_oe_, this->pin_clk_);
}

}  // namespace fm6373_hub75
}  // namespace esphome
