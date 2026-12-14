import inspect

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome import pins
from esphome.components import display, esp32
from esphome.core import CORE
from esphome.const import (
    CONF_BRIGHTNESS,
    CONF_HEIGHT,
    CONF_ID,
    CONF_LAMBDA,
    CONF_WIDTH,
)

AUTO_LOAD = ["display"]
DEPENDENCIES = ["esp32"]

CONF_R1_PIN = "r1_pin"
CONF_G1_PIN = "g1_pin"
CONF_B1_PIN = "b1_pin"
CONF_R2_PIN = "r2_pin"
CONF_G2_PIN = "g2_pin"
CONF_B2_PIN = "b2_pin"
CONF_A_PIN = "a_pin"
CONF_B_PIN = "b_pin"
CONF_C_PIN = "c_pin"
CONF_D_PIN = "d_pin"
CONF_E_PIN = "e_pin"
CONF_LAT_PIN = "lat_pin"
CONF_OE_PIN = "oe_pin"
CONF_CLK_PIN = "clk_pin"

CONF_RGB_ORDER = "rgb_order"
CONF_REGISTER_PROFILE = "register_profile"
CONF_ROW_ADDR_TYPE = "row_addr_type"
CONF_CLOCK_SPEED = "clock_speed"
CONF_CLOCK_PHASE = "clock_phase"
CONF_INVERT_OE = "invert_oe"
CONF_I2S_PORT = "i2s_port"
CONF_EXTRA_ROW_CYCLES = "extra_row_cycles"
CONF_DRIVER_MODE = "driver_mode"
CONF_TEST_PATTERN = "test_pattern"

fm6373_hub75_ns = cg.esphome_ns.namespace("fm6373_hub75")
FM6373Hub75Display = fm6373_hub75_ns.class_(
    "FM6373Hub75Display", display.DisplayBuffer
)

RgbOrder = fm6373_hub75_ns.enum("RgbOrder")
RGB_ORDERS = {
    "RGB": RgbOrder.RGB_ORDER_RGB,
    "RBG": RgbOrder.RGB_ORDER_RBG,
    "GRB": RgbOrder.RGB_ORDER_GRB,
    "GBR": RgbOrder.RGB_ORDER_GBR,
    "BRG": RgbOrder.RGB_ORDER_BRG,
    "BGR": RgbOrder.RGB_ORDER_BGR,
}

RegisterProfile = fm6373_hub75_ns.enum("RegisterProfile")
REGISTER_PROFILES = {
    "tc7559kb_64s": RegisterProfile.PROFILE_TC7559KB_64S,
    "dp32020b_64s": RegisterProfile.PROFILE_DP32020B_64S,
}

DriverMode = fm6373_hub75_ns.enum("DriverMode")
DRIVER_MODES = {
    "i2s_dma": DriverMode.DRIVER_MODE_I2S_DMA,
    "hybrid_dma": DriverMode.DRIVER_MODE_HYBRID_DMA,
    "direct_gpio": DriverMode.DRIVER_MODE_DIRECT_GPIO,
}

CLOCK_SPEEDS = {
    4000000: 4000000,
    5000000: 5000000,
    6666667: 6666667,
    8000000: 8000000,
    10000000: 10000000,
}


def _validate_width(value):
    value = cv.int_range(min=16, max=256)(value)
    if value % 16 != 0:
        raise cv.Invalid("width must be a multiple of 16 (FM6373 has 16 channels/chip)")
    return value


CONFIG_SCHEMA = cv.All(
    display.FULL_DISPLAY_SCHEMA.extend(
        {
            cv.GenerateID(): cv.declare_id(FM6373Hub75Display),
            cv.Optional(CONF_WIDTH, default=128): _validate_width,
            cv.Optional(CONF_HEIGHT, default=64): cv.int_range(min=16, max=128),
            cv.Optional(CONF_BRIGHTNESS, default=40): cv.int_range(min=0, max=100),
            cv.Optional(CONF_RGB_ORDER, default="RGB"): cv.enum(
                RGB_ORDERS, upper=True
            ),
            cv.Optional(
                CONF_REGISTER_PROFILE, default="tc7559kb_64s"
            ): cv.enum(REGISTER_PROFILES, lower=True),
            cv.Optional(CONF_ROW_ADDR_TYPE, default=2): cv.one_of(1, 2, int=True),
            cv.Optional(CONF_CLOCK_SPEED, default=8000000): cv.one_of(
                *CLOCK_SPEEDS.keys(), int=True
            ),
            cv.Optional(CONF_CLOCK_PHASE, default=False): cv.boolean,
            cv.Optional(CONF_INVERT_OE, default=False): cv.boolean,
            cv.Optional(CONF_I2S_PORT, default=1): cv.one_of(0, 1, int=True),
            cv.Optional(CONF_EXTRA_ROW_CYCLES, default=1): cv.int_range(
                min=0, max=8
            ),
            cv.Optional(CONF_DRIVER_MODE, default="hybrid_dma"): cv.enum(
                DRIVER_MODES, lower=True
            ),
            cv.Optional(CONF_TEST_PATTERN, default=False): cv.boolean,
            # Default pins match Brian Lough's ESP32-Trinity board
            cv.Optional(CONF_R1_PIN, default=25): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_G1_PIN, default=26): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_B1_PIN, default=27): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_R2_PIN, default=14): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_G2_PIN, default=12): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_B2_PIN, default=13): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_A_PIN, default=23): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_B_PIN, default=19): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_C_PIN, default=5): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_D_PIN, default=17): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_E_PIN, default=18): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_LAT_PIN, default=4): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_OE_PIN, default=15): pins.internal_gpio_output_pin_number,
            cv.Optional(CONF_CLK_PIN, default=16): pins.internal_gpio_output_pin_number,
        }
    ).extend(cv.polling_component_schema("100ms")),
    cv.only_on_esp32,
    esp32.only_on_variant(supported=[esp32.VARIANT_ESP32]),
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await display.register_display(var, config)

    cg.add(var.set_dimensions(config[CONF_WIDTH], config[CONF_HEIGHT]))
    cg.add(var.set_brightness(config[CONF_BRIGHTNESS]))
    cg.add(var.set_rgb_order(config[CONF_RGB_ORDER]))
    cg.add(var.set_register_profile(config[CONF_REGISTER_PROFILE]))
    cg.add(var.set_row_addr_type(config[CONF_ROW_ADDR_TYPE]))
    cg.add(var.set_clock_speed(config[CONF_CLOCK_SPEED]))
    cg.add(var.set_clock_phase(config[CONF_CLOCK_PHASE]))
    cg.add(var.set_invert_oe(config[CONF_INVERT_OE]))
    cg.add(var.set_i2s_port(config[CONF_I2S_PORT]))
    cg.add(var.set_extra_row_cycles(config[CONF_EXTRA_ROW_CYCLES]))
    cg.add(var.set_driver_mode(config[CONF_DRIVER_MODE]))
    cg.add(var.set_test_pattern(config[CONF_TEST_PATTERN]))

    # Enable ESPHome's global OTA state listener when any OTA component is present,
    # without requiring an ota: component in YAML or any user-side OTA triggers.
    if "ota" in CORE.loaded_integrations or "ota" in CORE.config:
        from esphome.components import ota

        if hasattr(ota, "request_ota_state_listeners"):
            res = ota.request_ota_state_listeners()
            if inspect.isawaitable(res):
                await res

    cg.add(
        var.set_pins(
            config[CONF_R1_PIN],
            config[CONF_G1_PIN],
            config[CONF_B1_PIN],
            config[CONF_R2_PIN],
            config[CONF_G2_PIN],
            config[CONF_B2_PIN],
            config[CONF_A_PIN],
            config[CONF_B_PIN],
            config[CONF_C_PIN],
            config[CONF_D_PIN],
            config[CONF_E_PIN],
            config[CONF_LAT_PIN],
            config[CONF_OE_PIN],
            config[CONF_CLK_PIN],
        )
    )

    if CONF_LAMBDA in config:
        lambda_ = await cg.process_lambda(
            config[CONF_LAMBDA],
            [(display.DisplayRef, "it")],
            return_type=cg.void,
        )
        cg.add(var.set_writer(lambda_))
