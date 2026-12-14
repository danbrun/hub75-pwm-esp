#pragma once

#include <atomic>
#include <cstdint>

#include "esphome/components/display/display_buffer.h"
#include "esphome/core/component.h"
#include "esphome/core/defines.h"
#ifdef USE_OTA_STATE_LISTENER
#include "esphome/components/ota/ota_backend.h"
#endif

#include <esp_intr_alloc.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#if __has_include(<rom/lldesc.h>)
#include <rom/lldesc.h>
#else
#include <soc/lldesc.h>
#endif
#include <soc/i2s_struct.h>

namespace esphome {
namespace fm6373_hub75 {

enum RgbOrder : uint8_t {
  RGB_ORDER_RGB = 0,
  RGB_ORDER_RBG,
  RGB_ORDER_GRB,
  RGB_ORDER_GBR,
  RGB_ORDER_BRG,
  RGB_ORDER_BGR,
};

enum RegisterProfile : uint8_t {
  PROFILE_TC7559KB_64S = 0,
  PROFILE_DP32020B_64S = 1,
};

enum DriverMode : uint8_t {
  DRIVER_MODE_I2S_DMA = 0,
  DRIVER_MODE_HYBRID_DMA = 1,
  DRIVER_MODE_DIRECT_GPIO = 2,
};

class FM6373Hub75Display : public display::DisplayBuffer
#ifdef USE_OTA_STATE_LISTENER
                           ,
                           public ota::OTAGlobalStateListener
#endif
{
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void update() override;
  void on_shutdown() override;
  float get_setup_priority() const override { return setup_priority::PROCESSOR; }

  display::DisplayType get_display_type() override {
    return display::DisplayType::DISPLAY_TYPE_COLOR;
  }
  int get_width_internal() override { return this->width_; }
  int get_height_internal() override { return this->height_; }

  void fill(Color color) override;

  // Configuration setters (called from ESPHome codegen)
  void set_dimensions(uint16_t width, uint16_t height) {
    this->width_ = width;
    this->height_ = height;
  }
  void set_pins(int8_t r1, int8_t g1, int8_t b1,
                int8_t r2, int8_t g2, int8_t b2,
                int8_t a, int8_t b, int8_t c, int8_t d, int8_t e,
                int8_t lat, int8_t oe, int8_t clk);
  void set_rgb_order(RgbOrder order) { this->rgb_order_ = order; }
  void set_register_profile(RegisterProfile profile) { this->profile_ = profile; }
  void set_row_addr_type(uint8_t type) { this->row_addr_type_ = type; }
  void set_clock_speed(uint32_t hz) { this->clock_speed_hz_ = hz; }
  void set_clock_phase(bool invert) { this->clock_phase_ = invert; }
  void set_invert_oe(bool invert) { this->invert_oe_ = invert; }
  void set_i2s_port(uint8_t port) { this->i2s_port_ = port; }
  void set_extra_row_cycles(uint8_t cycles) { this->extra_row_cycles_ = cycles; }
  void set_driver_mode(DriverMode mode) { this->driver_mode_ = mode; }
  void set_test_pattern(bool enable) { this->test_pattern_ = enable; }

  // Runtime controls (safe to call from ESPHome lambdas / HA entities)
  void set_brightness(uint8_t brightness_pct);
  uint8_t get_brightness() const { return this->brightness_pct_; }
  void set_enabled(bool enabled);
  bool is_enabled() const { return this->enabled_.load(std::memory_order_relaxed); }

  // OTA pause/resume hooks (invoked automatically via ESPHome global OTA state listener)
  void pause_for_ota();
  void resume_from_ota();
#ifdef USE_OTA_STATE_LISTENER
  void on_ota_global_state(ota::OTAState state, float progress, uint8_t error,
                           ota::OTAComponent *comp) override;
#endif

 protected:
  void draw_absolute_pixel_internal(int x, int y, Color color) override;

 private:
  // Verified FM6373 + TC7559KB 64S timing constants (spwm-panel-config.cc / FM6373_SIGNAL_SPEC.md)
  static constexpr int ROW_CLKS = 112;
  static constexpr int FIRST_OE_CLKS = 12;
  static constexpr int OE_CLKS = 4;
  static constexpr int LOOK_BEHIND = 16;
  static constexpr int ADVANCE_PHASE = ROW_CLKS - LOOK_BEHIND;  // 96
  static constexpr int A_PULSE_START = 7;                       // centered 2-clk pulse in 16 blank clks
  static constexpr int A_PULSE_END = 9;
  static constexpr int TYPE2_B_PULSE_START = 5;                 // 2 clks before A
  static constexpr int CHANNELS_PER_CHIP = 16;
  static constexpr uint32_t FRAME_END_SLEEP_US = 300;           // exact inter-frame idle pause

  // 16-bit parallel I2S LCD data bus bit positions (I2SnO_DATA_OUT8_IDX + bit)
  static constexpr uint16_t BIT_R1 = (1u << 0);
  static constexpr uint16_t BIT_G1 = (1u << 1);
  static constexpr uint16_t BIT_B1 = (1u << 2);
  static constexpr uint16_t BIT_R2 = (1u << 3);
  static constexpr uint16_t BIT_G2 = (1u << 4);
  static constexpr uint16_t BIT_B2 = (1u << 5);
  static constexpr uint16_t BIT_A = (1u << 6);
  static constexpr uint16_t BIT_B = (1u << 7);
  static constexpr uint16_t BIT_C = (1u << 8);
  static constexpr uint16_t BIT_D = (1u << 9);
  static constexpr uint16_t BIT_E = (1u << 10);
  static constexpr uint16_t BIT_LAT = (1u << 11);
  static constexpr uint16_t BIT_OE = (1u << 12);

  // Multi-slot DMA ring geometry: 6 slots x 4,096 16-bit samples (2,048 uint32_t pairs = 8,192 B
  // per slot, 48 KB total), split across 4 linked descriptors of 2,048 B each. Pre-filling 3 slots
  // during the 300 us inter-frame pause and keeping 6 slots (3.07 ms at 8 MHz) buffered ahead
  // prevents DMA underruns even during Wi-Fi/API/flash activity.
  static constexpr uint32_t DMA_RING_SLOTS = 6;
  static constexpr uint32_t DMA_PREFILL_SLOTS = 3;
  static constexpr uint32_t DMA_HALF_SAMPLES = 4096;
  static constexpr uint32_t DMA_HALF_WORDS32 = DMA_HALF_SAMPLES / 2;
  static constexpr uint32_t DESC_PER_HALF = 4;
  static constexpr uint32_t DESC_SAMPLES = DMA_HALF_SAMPLES / DESC_PER_HALF;  // 1024 samples = 2048 B
  static constexpr uint32_t DESC_BYTES = DESC_SAMPLES * sizeof(uint16_t);

  bool init_gpio_pins_();
  bool build_waveforms_();
  bool init_i2s_dma_();
  void connect_i2s_pins_();
  void disconnect_i2s_pins_to_gpio_idle_();
  void rebuild_gamma_luts_(uint8_t brightness_pct);
  void draw_builtin_test_pattern_(uint8_t fb_idx);
  void stop_refresh_task_();

  // DMA waveform & buffer helpers (NOTE: IRAM_ATTR placed only on .cpp definitions)
  void patch_head_reg3_(uint16_t wr, uint16_t wg, uint16_t wb);
  lldesc_t *configure_slot_descriptors_(uint8_t slot, uint32_t word_count32);
  void fill_half_words32_(uint32_t *dst32, uint32_t start_word32, uint32_t word_count32,
                          bool blank_frame);
  void record_fill_time_(uint32_t fill_us);

  // Direct-GPIO bit-bang helpers (used by hybrid_dma Phase 1+2 and direct_gpio fallback)
  void gpio_send_lat_pulses_(int pulses);
  void gpio_send_register_fixed_(uint16_t word);
  void gpio_send_register_rgb_(uint16_t wr, uint16_t wg, uint16_t wb);
  void emit_frame_direct_gpio_(bool blank_frame);

  static void i2s_isr_trampoline_(void *arg);
  void handle_i2s_isr_();

  static void refresh_task_trampoline_(void *arg);
  void refresh_task_loop_dma_();
  void refresh_task_loop_gpio_();
  void park_refresh_task_();

  // Panel geometry & YAML options
  uint16_t width_{128};
  uint16_t height_{64};
  uint16_t chips_{8};
  uint8_t brightness_pct_{40};
  RgbOrder rgb_order_{RGB_ORDER_RGB};
  RegisterProfile profile_{PROFILE_TC7559KB_64S};
  DriverMode driver_mode_{DRIVER_MODE_HYBRID_DMA};
  uint8_t row_addr_type_{2};
  uint32_t clock_speed_hz_{8000000};
  uint32_t actual_clk_hz_{8000000};
  bool clock_phase_{false};
  bool invert_oe_{false};
  bool test_pattern_{false};
  uint8_t i2s_port_{1};
  uint8_t extra_row_cycles_{1};

  // Pin assignments (ESP32-Trinity defaults — all on GPIO 0..31)
  int8_t pin_r1_{25}, pin_g1_{26}, pin_b1_{27};
  int8_t pin_r2_{14}, pin_g2_{12}, pin_b2_{13};
  int8_t pin_a_{23}, pin_b_{19}, pin_c_{5}, pin_d_{17}, pin_e_{18};
  int8_t pin_lat_{4}, pin_oe_{15}, pin_clk_{16};
  int8_t bus_pins_[16]{};

  // 16-bit I2S parallel bus color & OE masks
  uint16_t bus_r_{0};
  uint16_t bus_g_{0};
  uint16_t bus_b_{0};
  uint16_t bus_rgb_{0};
  uint16_t oe_on_bit_{BIT_OE};
  uint16_t oe_off_bit_{0};

  // Native ESP32 GPIO 0..31 bitmasks (for hybrid_dma Phase 1+2 and direct_gpio fallback)
  uint32_t mask_r_{0};
  uint32_t mask_g_{0};
  uint32_t mask_b_{0};
  uint32_t mask_rgb_{0};
  uint32_t mask_a_{0};
  uint32_t mask_b_row_{0};
  uint32_t mask_c_{0};
  uint32_t mask_row_abc_{0};
  uint32_t mask_lat_{0};
  uint32_t mask_oe_{0};
  uint32_t mask_clk_{0};
  uint32_t gpio_oe_on_{0};
  uint32_t gpio_oe_off_{0};

  // Double-buffered RGB565 framebuffers stored directly in (row, ch, chip) upload order (32 KB total)
  uint16_t *fb_[2]{nullptr, nullptr};
  std::atomic<uint8_t> front_fb_{0};
  uint8_t back_fb_{1};
  std::atomic<bool> swap_pending_{false};
  std::atomic<bool> enabled_{true};
  std::atomic<bool> ota_paused_{false};
  std::atomic<bool> refresh_parked_{false};
  std::atomic<bool> running_{false};

  // Double-buffered pre-expanded CIE1931 11-bit ([15:5]) LUTs:
  // - In DMA modes: 8 x uint32_t I2S-FIFO-swapped 16-bit bus pairs per level (8 KB total)
  // - In direct_gpio mode: 16 x uint32_t GPIO 0..31 masks per level (16 KB total)
  uint32_t *lut_r32_[2]{nullptr, nullptr};
  uint32_t *lut_g32_[2]{nullptr, nullptr};
  uint32_t *lut_b32_[2]{nullptr, nullptr};
  std::atomic<uint8_t> active_lut_{0};

  // Precomputed frame waveform templates (all 16-sample / 8-word32 aligned for DMA modes)
  uint32_t *head_32_{nullptr};        // Phases 1..3 (i2s_dma) or Phase 3 (hybrid_dma)
  uint32_t *ctrl_blocks_32_{nullptr}; // [ctrl_block_count_ * 8] periodic (OE|A|B|C) ring for Phase 4
  uint32_t *tail_32_{nullptr};        // Phases 5..7 + trailing idle release samples
  uint32_t head_words32_{0};
  uint32_t reg3_sample_offset_{0};
  uint32_t upload_chips_total_{0};
  uint32_t upload_words32_{0};
  uint32_t ctrl_block_count_{0};
  uint32_t tail_words32_{0};
  uint32_t total_words32_{0};

  // Precomputed GPIO 0..31 control tables (allocated only in direct_gpio mode)
  uint32_t *gpio_ctrl_ring_{nullptr};
  uint32_t *gpio_tail_{nullptr};
  uint32_t gpio_ctrl_ring_len_{0};
  uint32_t gpio_tail_len_{0};

  // I2S DMA hardware handles & multi-slot ring buffers
  i2s_dev_t *i2s_dev_{nullptr};
  int iomux_clock_{0};
  int iomux_signal_base_{0};
  intr_handle_t isr_handle_{nullptr};
  uint32_t *dma_buf32_[DMA_RING_SLOTS]{};
  lldesc_t *desc_[DMA_RING_SLOTS]{};
  portMUX_TYPE gpio_init_mux_ = portMUX_INITIALIZER_UNLOCKED;

  // Register sequence state (owned by refresh_task_)
  const uint16_t *reg_seq_r_{nullptr};
  const uint16_t *reg_seq_g_{nullptr};
  const uint16_t *reg_seq_b_{nullptr};
  uint8_t reg_seq_index_{0};

  TaskHandle_t refresh_task_{nullptr};

  // ISR <-> task synchronization & runtime telemetry
  // Single-producer (ISR) / single-consumer (refresh_task_) counters use volatile rather than
  // std::atomic::fetch_add so the IRAM ISR never invokes an out-of-line libatomic helper in flash.
  volatile uint32_t isr_half_done_count_{0};
  volatile bool isr_frame_eof_{false};
  volatile uint32_t isr_eof_count_{0};
  std::atomic<uint32_t> frame_count_{0};
  std::atomic<uint32_t> underrun_count_{0};
  std::atomic<uint32_t> last_frame_us_{0};
  std::atomic<uint32_t> fill_us_sum_{0};
  std::atomic<uint32_t> fill_count_{0};
  std::atomic<uint32_t> fill_us_max_{0};
  uint32_t last_diag_log_ms_{0};
  uint32_t last_diag_frames_{0};
};

}  // namespace fm6373_hub75
}  // namespace esphome
