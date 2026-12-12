import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import spi, switch, number, button
from esphome.const import (
    CONF_ID,
    CONF_CS_PIN,
)
from esphome import pins

DEPENDENCIES = ["spi", "switch", "number", "button"]
AUTO_LOAD = ["switch", "number", "button"]

proflame2_ns = cg.esphome_ns.namespace("proflame2")
ProFlame2Component = proflame2_ns.class_(
    "ProFlame2Component", cg.Component, spi.SPIDevice
)

ProFlame2Switch = proflame2_ns.class_("ProFlame2Switch", switch.Switch)
SwitchType = proflame2_ns.enum("SwitchType", is_class=True)

ProFlame2Number = proflame2_ns.class_("ProFlame2Number", number.Number)
NumberType = proflame2_ns.enum("NumberType", is_class=True)

ProFlame2SendButton = proflame2_ns.class_("ProFlame2SendButton", button.Button)

CONF_GDO0_PIN = "gdo0_pin"
CONF_SERIAL_NUMBER = "serial_number"
CONF_SEND = "send"

# YAML key -> (C++ type enum value, parent setter that stores the entity)
SWITCHES = {
    "power": (SwitchType.POWER, "set_power_switch"),
    "pilot": (SwitchType.PILOT, "set_pilot_switch"),
    "aux": (SwitchType.AUX, "set_aux_switch"),
    "secondary_flame": (SwitchType.SECONDARY_FLAME, "set_secondary_flame_switch"),
    "thermostat": (SwitchType.THERMOSTAT, "set_thermostat_switch"),
}

NUMBERS = {
    "flame": (NumberType.FLAME, "set_flame_number"),
    "fan": (NumberType.FAN, "set_fan_number"),
    "light": (NumberType.LIGHT, "set_light_number"),
}

# All levels are 3-bit fields on the wire, but the fireplace only uses 0-6.
LEVEL_MIN = 0
LEVEL_MAX = 6

CONFIG_SCHEMA = (
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ProFlame2Component),
            cv.Required(CONF_CS_PIN): pins.gpio_output_pin_schema,
            cv.Optional(CONF_GDO0_PIN): pins.gpio_input_pin_schema,
            # Only 24 bits are transmitted (3 serial bytes in the packet)
            cv.Optional(CONF_SERIAL_NUMBER, default=0x345678): cv.All(
                cv.hex_uint32_t, cv.Range(max=0xFFFFFF)
            ),
            cv.Optional(CONF_SEND): button.button_schema(ProFlame2SendButton),
        }
    )
    .extend({cv.Optional(key): switch.switch_schema(ProFlame2Switch) for key in SWITCHES})
    .extend({cv.Optional(key): number.number_schema(ProFlame2Number) for key in NUMBERS})
    .extend(spi.spi_device_schema())
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await spi.register_spi_device(var, config)

    cg.add(var.set_serial_number(config[CONF_SERIAL_NUMBER]))

    if CONF_GDO0_PIN in config:
        pin = await cg.gpio_pin_expression(config[CONF_GDO0_PIN])
        cg.add(var.set_gdo0_pin(pin))

    for key, (switch_type, setter) in SWITCHES.items():
        if conf := config.get(key):
            sw = await switch.new_switch(conf)
            cg.add(sw.set_parent(var))
            cg.add(sw.set_type(switch_type))
            cg.add(getattr(var, setter)(sw))

    for key, (number_type, setter) in NUMBERS.items():
        if conf := config.get(key):
            num = await number.new_number(
                conf, min_value=LEVEL_MIN, max_value=LEVEL_MAX, step=1
            )
            cg.add(num.set_parent(var))
            cg.add(num.set_type(number_type))
            cg.add(getattr(var, setter)(num))

    if conf := config.get(CONF_SEND):
        btn = await button.new_button(conf)
        cg.add(btn.set_parent(var))
