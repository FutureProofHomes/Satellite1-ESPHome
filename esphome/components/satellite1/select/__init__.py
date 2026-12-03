import esphome.codegen as cg
from esphome.components import select
import esphome.config_validation as cv
import esphome.final_validate as fv
from esphome.const import CONF_NAME
from esphome.core import CORE

from ..satellite1 import CONF_SATELLITE1, Satellite1, namespace
from ..speaker_eq import BYPASS_NAME, CONF_PROFILES, CONF_SPEAKER_EQ

DEPENDENCIES = ["satellite1"]

SpeakerEqSelect = namespace.class_("SpeakerEqSelect", select.Select, cg.Component)

CONFIG_SCHEMA = (
    select.select_schema(SpeakerEqSelect)
    .extend({cv.GenerateID(CONF_SATELLITE1): cv.use_id(Satellite1)})
    .extend(cv.COMPONENT_SCHEMA)
)


def parent_config(full_config, parent_id):
    return full_config.get_config_for_path(full_config.get_path_for_id(parent_id)[:-1])


def validate_parent(config):
    if CONF_SPEAKER_EQ not in parent_config(fv.full_config.get(), config[CONF_SATELLITE1]):
        raise cv.Invalid("The Satellite1 select requires speaker_eq on its parent", [CONF_SATELLITE1])
    return config


FINAL_VALIDATE_SCHEMA = validate_parent


async def to_code(config):
    profiles = parent_config(CORE.config, config[CONF_SATELLITE1])[CONF_SPEAKER_EQ][CONF_PROFILES]
    var = await select.new_select(
        config, options=[BYPASS_NAME, *(profile[CONF_NAME] for profile in profiles)]
    )
    await cg.register_component(var, config)
    parent = await cg.get_variable(config[CONF_SATELLITE1])
    cg.add(var.set_speaker_eq(parent.get_speaker_eq()))
