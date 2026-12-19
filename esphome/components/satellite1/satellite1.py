import esphome.codegen as cg
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome import automation, pins

from esphome.components.spi import (
    CONF_INTERFACE_INDEX,
    SPIDevice,
    register_spi_device,
    spi_device_schema,
)

from esphome.const import CONF_CLK_PIN, CONF_ID, CONF_MOSI_PIN, CONF_NUMBER, CONF_SPI_ID, CONF_TRIGGER_ID
from esphome.core import CORE

from .speaker_eq import CONF_PROFILES, CONF_SPEAKER_EQ, SPEAKER_EQ_SCHEMA, register_profiles

namespace = cg.esphome_ns.namespace("satellite1")
Satellite1 = namespace.class_("Satellite1", SPIDevice, cg.Component)
Satellite1SPIService = namespace.class_("Satellite1SPIService", cg.Parented.template(Satellite1))


XMOSHardwareResetAction = namespace.class_(
    "XMOSHardwareResetAction", automation.Action
)

XMOSConnectedStateTrigger = namespace.class_(
    "XMOSConnectedStateTrigger", automation.Trigger
)

XMOSNoResponseStateTrigger = namespace.class_(
    "XMOSNoResponseStateTrigger", automation.Trigger
)



CONF_SATELLITE1 = "satellite1"
CONF_XMOS_RST_PIN = "xmos_rst_pin"
CONF_SPI_DRIVE_STRENGTH = "spi_drive_strength"
CONF_ON_XMOS_NO_RESPONSE = "on_xmos_no_response"
CONF_ON_XMOS_CONNECTED = "on_xmos_connected"

SAT1_CONFIG_SCHEMA = (
     cv.Schema({
        cv.GenerateID(): cv.declare_id(Satellite1),
        cv.Optional(CONF_XMOS_RST_PIN, default="GPIO12"): pins.gpio_output_pin_schema,
        cv.Optional("audio_startup_check", default=False): cv.boolean,
        cv.Optional(CONF_SPI_DRIVE_STRENGTH): cv.int_range(min=0, max=3),
        cv.Optional(CONF_SPEAKER_EQ): SPEAKER_EQ_SCHEMA,

        cv.Optional(CONF_ON_XMOS_CONNECTED): automation.validate_automation({
                cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(XMOSConnectedStateTrigger),
        }),
        cv.Optional(CONF_ON_XMOS_NO_RESPONSE): automation.validate_automation({
                cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(XMOSNoResponseStateTrigger),
        }),

    }).extend(spi_device_schema(True, "8MHz", "MODE3"))
)


def _spi_bus_config(full_config, spi_id):
    path = full_config.get_path_for_id(spi_id)[:-1]
    return full_config.get_config_for_path(path)


def validate_spi_drive_strength(config):
    if CONF_SPI_DRIVE_STRENGTH in config:
        cv.only_on_esp32(config)
        bus = _spi_bus_config(fv.full_config.get(), config[CONF_SPI_ID])
        if CONF_INTERFACE_INDEX not in bus or CONF_CLK_PIN not in bus or CONF_MOSI_PIN not in bus:
            raise cv.Invalid("spi_drive_strength requires a hardware SPI bus with clk_pin and mosi_pin")
    return config


async def register_satellite1(config) :
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await register_spi_device(var, config)
    if CONF_SPI_DRIVE_STRENGTH in config:
        bus = _spi_bus_config(CORE.config, config[CONF_SPI_ID])
        cg.add(var.set_spi_drive_strength(
            bus[CONF_CLK_PIN][CONF_NUMBER],
            bus[CONF_MOSI_PIN][CONF_NUMBER],
            config[CONF_SPI_DRIVE_STRENGTH],
        ))
    
    rst_pin = await cg.gpio_pin_expression(config[CONF_XMOS_RST_PIN])
    cg.add(var.set_xmos_rst_pin(rst_pin))
    cg.add(var.set_audio_startup_check(config["audio_startup_check"]))
    if CONF_SPEAKER_EQ in config:
        register_profiles(var, config[CONF_ID], config[CONF_SPEAKER_EQ][CONF_PROFILES])
    
    for conf in config.get(CONF_ON_XMOS_CONNECTED, []):
         trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var )
         await automation.build_automation(trigger, [], conf)
    
    for conf in config.get(CONF_ON_XMOS_NO_RESPONSE, []):
         trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var )
         await automation.build_automation(trigger, [], conf)
    
    return var


RESET_XMOS_ACTION_SCHEMA = automation.maybe_simple_id(
    {
        cv.GenerateID(CONF_SATELLITE1): cv.use_id(Satellite1)
    }
)
@automation.register_action(
    "satellite1.xmos_hardware_reset", 
    XMOSHardwareResetAction, 
    RESET_XMOS_ACTION_SCHEMA,
    synchronous=True,
)
async def erase_memory_action_to_code(config, action_id, template_arg, args):
    var = cg.new_Pvariable(action_id, template_arg)
    await cg.register_parented(var, config[CONF_SATELLITE1])
    return var
