from esphome import automation
import esphome.codegen as cg
from esphome.components.ethernet import CONF_SPI_MODE, EthernetComponent
from esphome.components.spi import CONF_INTERFACE_INDEX
import esphome.config_validation as cv
from esphome.const import (
    CONF_CS_PIN,
    CONF_ENABLE_ON_BOOT,
    CONF_ID,
    CONF_SPI_ID,
    CONF_TYPE,
)
from esphome.core import CORE
import esphome.final_validate as fv
from esphome.types import ConfigType

DEPENDENCIES = ["esp32", "ethernet", "spi", "wifi"]
DOMAIN = "w5500_link_monitor"
CONF_ETHERNET_ID = "ethernet_id"
CONF_STATE_ID = "state_id"
CONF_ON_LINK_UP = "on_link_up"
CONF_ON_LINK_DOWN = "on_link_down"
CONF_CONTROLLER_ID = "controller_id"
CONF_ETHERNET_TIMEOUT = "ethernet_timeout"

monitor_ns = cg.esphome_ns.namespace(DOMAIN)
W5500LinkMonitor = monitor_ns.class_("W5500LinkMonitor", cg.PollingComponent)
NetworkState = cg.esphome_ns.namespace("network_switching").class_(
    "NetworkState", cg.Component
)
NetworkController = cg.esphome_ns.namespace("network_switching").class_(
    "NetworkController", cg.Component
)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(W5500LinkMonitor),
            cv.GenerateID(CONF_STATE_ID): cv.declare_id(NetworkState),
            cv.Optional(CONF_CONTROLLER_ID): cv.declare_id(NetworkController),
            cv.Optional(
                CONF_ETHERNET_TIMEOUT, default="30s"
            ): cv.positive_time_period_milliseconds,
            cv.Required(CONF_ETHERNET_ID): cv.use_id(EthernetComponent),
            cv.Optional(CONF_ON_LINK_UP): automation.validate_automation(),
            cv.Optional(CONF_ON_LINK_DOWN): automation.validate_automation(),
        }
    ).extend(cv.polling_component_schema("2s")),
    cv.only_on_esp32,
)


def _declaring_config(full_config: ConfigType, id_: object) -> ConfigType:
    path = full_config.get_path_for_id(id_)[:-1]
    return full_config.get_config_for_path(path)


def _final_validate(config: ConfigType) -> ConfigType:
    full_config = fv.full_config.get()
    ethernet = _declaring_config(full_config, config[CONF_ETHERNET_ID])
    if ethernet[CONF_TYPE] != "W5500":
        raise cv.Invalid("The link monitor requires W5500 Ethernet")
    if ethernet[CONF_ENABLE_ON_BOOT]:
        raise cv.Invalid("Ethernet must have enable_on_boot: false")
    if CONF_SPI_ID not in ethernet:
        raise cv.Invalid(
            "The link monitor requires Ethernet to reference a shared spi_id"
        )
    bus = _declaring_config(full_config, ethernet[CONF_SPI_ID])
    if CONF_INTERFACE_INDEX not in bus:
        raise cv.Invalid("The shared SPI bus must use a hardware interface")
    if ethernet.get(CONF_SPI_MODE, 0) not in (0, 3):
        raise cv.Invalid("W5500 link monitoring supports only SPI modes 0 and 3")
    if full_config["wifi"][CONF_ENABLE_ON_BOOT]:
        raise cv.Invalid("Wi-Fi must have enable_on_boot: false")
    if full_config.get("esp32_ble", {}).get(CONF_ENABLE_ON_BOOT, False):
        raise cv.Invalid("BLE must have enable_on_boot: false")
    if CONF_CONTROLLER_ID in config and "esp32_ble" not in full_config:
        raise cv.Invalid("The network controller requires esp32_ble")
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


def FILTER_SOURCE_FILES() -> list[str]:
    if CONF_CONTROLLER_ID not in CORE.config[DOMAIN]:
        return ["network_controller.cpp"]
    return []


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    state = cg.new_Pvariable(config[CONF_STATE_ID])
    await cg.register_component(state, {})
    ethernet_config = _declaring_config(CORE.config, config[CONF_ETHERNET_ID])
    ethernet = await cg.get_variable(config[CONF_ETHERNET_ID])
    cg.add(var.set_ethernet(ethernet))
    cg.add(var.set_spi_parent(await cg.get_variable(ethernet_config[CONF_SPI_ID])))
    cg.add(var.set_cs_pin(ethernet_config[CONF_CS_PIN]))
    cg.add(var.set_spi_mode(ethernet_config.get(CONF_SPI_MODE, 0)))
    if CONF_CONTROLLER_ID in config:
        controller = cg.new_Pvariable(config[CONF_CONTROLLER_ID])
        await cg.register_component(controller, {})
        cg.add(controller.set_monitor(var))
        cg.add(controller.set_state(state))
        cg.add(controller.set_ethernet(ethernet))
        cg.add(controller.set_ethernet_timeout(config[CONF_ETHERNET_TIMEOUT]))
    for key, method in (
        (CONF_ON_LINK_UP, "add_on_link_up_callback"),
        (CONF_ON_LINK_DOWN, "add_on_link_down_callback"),
    ):
        for conf in config.get(key, []):
            await automation.build_callback_automation(var, method, [], conf)
