import gzip
from pathlib import Path

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import (
    binary_sensor,
    button,
    mdns,
    sensor,
    socket,
    switch,
    text_sensor,
    uart,
)
from esphome.components.esp32 import include_builtin_idf_component
from esphome.const import (
    CONF_DISABLED_BY_DEFAULT,
    CONF_ESPHOME,
    CONF_ID,
    CONF_NAME,
    DEVICE_CLASS_DISTANCE,
    DEVICE_CLASS_ILLUMINANCE,
    DEVICE_CLASS_OCCUPANCY,
    ENTITY_CATEGORY_DIAGNOSTIC,
    STATE_CLASS_MEASUREMENT,
    UNIT_CENTIMETER,
    UNIT_PERCENT,
    Framework,
)
from esphome.core import HexInt
import esphome.final_validate as fv

CODEOWNERS = ["@FutureProofHomes"]
DEPENDENCIES = ["network", "uart"]
AUTO_LOAD = ["binary_sensor", "button", "sensor", "switch", "text_sensor"]
MULTI_CONF = False


def _consume_sockets(config):
    """Register socket needs for this component."""
    # Example: 1 web-server
    socket.consume_sockets(1, "satellite1_radar")(config)
    return config


CONF_LD2410_HTML_ID = "ld2410_html_id"
CONF_LD2450_HTML_ID = "ld2450_html_id"
CONF_SATELLITE1_RADAR_ID = "satellite1_radar_id"

satellite1_radar_ns = cg.esphome_ns.namespace("satellite1_radar")
Satellite1Radar = satellite1_radar_ns.class_(
    "Satellite1Radar", cg.Component, uart.UARTDevice
)
Satellite1RadarButton = satellite1_radar_ns.class_(
    "Satellite1RadarButton", button.Button
)
Satellite1RadarTunerSwitch = satellite1_radar_ns.class_(
    "Satellite1RadarTunerSwitch", switch.Switch
)


def _entity(schema, name, disabled_by_default=False):
    """Built-in radar entity.

    Every entity of both radar models is created at code generation, because
    ESPHome no longer supports registering entities at run time. Entities the
    detected radar does not use are hidden before setup completes.
    """
    default = {CONF_NAME: name}
    if disabled_by_default:
        default[CONF_DISABLED_BY_DEFAULT] = True
    return schema, default


def _distance_sensor(entity_category=cv.UNDEFINED):
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_CENTIMETER,
        accuracy_decimals=0,
        device_class=DEVICE_CLASS_DISTANCE,
        state_class=STATE_CLASS_MEASUREMENT,
        entity_category=entity_category,
    )


def _energy_sensor():
    return sensor.sensor_schema(
        unit_of_measurement=UNIT_PERCENT,
        icon="mdi:signal",
        accuracy_decimals=0,
        state_class=STATE_CLASS_MEASUREMENT,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    )


def _count_sensor(icon):
    return sensor.sensor_schema(
        icon=icon,
        accuracy_decimals=0,
        state_class=STATE_CLASS_MEASUREMENT,
    )


def _diagnostic_button(icon):
    return button.button_schema(
        Satellite1RadarButton,
        icon=icon,
        entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
    )


_target_text_sensor = text_sensor.text_sensor_schema(icon="mdi:motion-sensor")

# Config key -> (schema, default config). The key also names the C++ setter: set_<key>().
# Names match the entities that were registered at run time before, so Home Assistant keeps them.
BINARY_SENSORS = {
    "presence_binary_sensor": _entity(
        binary_sensor.binary_sensor_schema(device_class=DEVICE_CLASS_OCCUPANCY),
        "Room Presence",
    ),
}

TEXT_SENSORS = {
    "firmware_text_sensor": _entity(
        text_sensor.text_sensor_schema(
            icon="mdi:chip", entity_category=ENTITY_CATEGORY_DIAGNOSTIC
        ),
        "Radar Firmware",
    ),
    "target_state_text_sensor": _entity(_target_text_sensor, "Radar Target"),
    # LD2450
    "zone_1_text_sensor": _entity(_target_text_sensor, "Radar Zone 1"),
    "zone_2_text_sensor": _entity(_target_text_sensor, "Radar Zone 2"),
    "zone_3_text_sensor": _entity(_target_text_sensor, "Radar Zone 3"),
}

SENSORS = {
    # LD2410
    "moving_distance_sensor": _entity(_distance_sensor(), "Radar Moving Distance"),
    "still_distance_sensor": _entity(_distance_sensor(), "Radar Still Distance"),
    "moving_energy_sensor": _entity(
        _energy_sensor(), "Radar Moving Energy", disabled_by_default=True
    ),
    "still_energy_sensor": _entity(
        _energy_sensor(), "Radar Still Energy", disabled_by_default=True
    ),
    "detection_distance_sensor": _entity(
        _distance_sensor(ENTITY_CATEGORY_DIAGNOSTIC),
        "Radar Detection Distance",
        disabled_by_default=True,
    ),
    "illuminance_sensor": _entity(
        sensor.sensor_schema(
            device_class=DEVICE_CLASS_ILLUMINANCE,
            state_class=STATE_CLASS_MEASUREMENT,
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
        ),
        "Radar Illuminance",
        disabled_by_default=True,
    ),
    # LD2450
    "target_count_sensor": _entity(
        _count_sensor("mdi:account-multiple"), "Radar Targets Total"
    ),
    "still_target_count_sensor": _entity(
        _count_sensor("mdi:account"), "Radar Targets Still"
    ),
    "moving_target_count_sensor": _entity(
        _count_sensor("mdi:account-arrow-right"), "Radar Targets Moving"
    ),
}

BUTTONS = {
    "factory_reset_button": _entity(
        _diagnostic_button("mdi:factory"), "Radar Factory Reset"
    ),
    "restart_button": _entity(_diagnostic_button("mdi:restart"), "Radar Restart"),
    # LD2410
    "query_params_button": _entity(
        _diagnostic_button("mdi:database-refresh"), "Radar Update Sensors"
    ),
}

SWITCHES = {
    "tuner_switch": _entity(
        switch.switch_schema(
            Satellite1RadarTunerSwitch,
            icon="mdi:tune-vertical",
            entity_category=ENTITY_CATEGORY_DIAGNOSTIC,
            default_restore_mode="ALWAYS_OFF",
        ),
        "Radar Tuner WebUI",
    ),
}

ENTITY_PLATFORMS = (
    (BINARY_SENSORS, binary_sensor.new_binary_sensor),
    (TEXT_SENSORS, text_sensor.new_text_sensor),
    (SENSORS, sensor.new_sensor),
    (BUTTONS, button.new_button),
    (SWITCHES, switch.new_switch),
)

CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(Satellite1Radar),
            cv.GenerateID(CONF_LD2410_HTML_ID): cv.declare_id(cg.uint8),
            cv.GenerateID(CONF_LD2450_HTML_ID): cv.declare_id(cg.uint8),
            **{
                cv.Optional(key, default=default): schema
                for entities, _ in ENTITY_PLATFORMS
                for key, (schema, default) in entities.items()
            },
        }
    )
    .extend(cv.COMPONENT_SCHEMA)
    .extend(uart.UART_DEVICE_SCHEMA),
    cv.only_with_framework(Framework.ESP_IDF),
    _consume_sockets,
)


def _final_validate(config):
    full_config = fv.full_config.get()[CONF_ESPHOME]
    if "web_server" not in full_config:
        mdns.COMPONENTS_WITH_MDNS_SERVICES = (
            *mdns.COMPONENTS_WITH_MDNS_SERVICES,
            "satellite1_radar",
        )
    return config


FINAL_VALIDATE_SCHEMA = _final_validate


async def to_code(config):
    include_builtin_idf_component("json")
    include_builtin_idf_component("esp_http_server")

    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)
    await uart.register_uart_device(var, config)

    for entities, new_entity in ENTITY_PLATFORMS:
        for key in entities:
            entity = await new_entity(config[key])
            cg.add(getattr(var, f"set_{key}")(entity))

    # Expose lightweight tuner HTTP endpoint to Home Assistant device info
    # so HA can show the Web UI link without enabling full web_server component.
    cg.add_define("USE_WEBSERVER")
    cg.add_define("USE_WEBSERVER_PORT", 80)

    base_dir = Path(__file__).parent
    ld2410_path = base_dir / "tuner_ui" / "radar_tuner_ld2410.html"
    ld2450_path = base_dir / "tuner_ui" / "radar_tuner_ld2450.html"

    ld2410_gz = gzip.compress(ld2410_path.read_bytes(), compresslevel=9)
    ld2450_gz = gzip.compress(ld2450_path.read_bytes(), compresslevel=9)

    ld2410_progmem = cg.progmem_array(
        config[CONF_LD2410_HTML_ID],
        tuple(map(HexInt, ld2410_gz)),
    )
    ld2450_progmem = cg.progmem_array(
        config[CONF_LD2450_HTML_ID],
        tuple(map(HexInt, ld2450_gz)),
    )

    cg.add(var.set_ld2410_html(ld2410_progmem, len(ld2410_gz)))
    cg.add(var.set_ld2450_html(ld2450_progmem, len(ld2450_gz)))
    return var
