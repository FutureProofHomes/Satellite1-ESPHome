"""Build-time speaker EQ configuration for the XMOS API 1.0 wire format."""

import math
import re
import struct

import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_NAME, CONF_TYPE

CONF_SPEAKER_EQ = "speaker_eq"
CONF_PROFILES = "profiles"
BYPASS_NAME = "Off"

# XMOS filter type codes and section costs.
FILTER_TYPES = {
    "peak": (1, 1),
    "low_shelf": (2, 1),
    "high_shelf": (3, 1),
    "high_pass": (4, 1),
    "low_pass": (5, 1),
    "high_pass_bw12": (6, 1),
    "high_pass_bw24": (7, 2),
    "high_pass_lr12": (8, 1),
    "high_pass_lr24": (9, 2),
    "low_pass_bw12": (10, 1),
    "low_pass_bw24": (11, 2),
    "low_pass_lr12": (12, 1),
    "low_pass_lr24": (13, 2),
}

MIN_GAIN_DB = struct.unpack("<f", struct.pack("<f", 0.01))[0]
MAX_PROFILE_ID_LENGTH = 63


def finite_range(minimum: float, maximum: float):
    def validate(value: float) -> float:
        if not math.isfinite(value) or not minimum <= value <= maximum:
            raise cv.Invalid(f"Expected a finite value between {minimum} and {maximum}")
        return value

    return cv.All(cv.float_, validate)


def validate_id(value: str) -> str:
    if value == "bypass" or not re.fullmatch(r"[a-z][a-z0-9_]*", value):
        raise cv.Invalid("Use a lowercase profile ID with letters, digits or underscores; bypass is reserved")
    if len(value) > MAX_PROFILE_ID_LENGTH:
        raise cv.Invalid(f"Profile IDs must be at most {MAX_PROFILE_ID_LENGTH} characters")
    return value


def validate_profiles(profiles: list[dict]) -> list[dict]:
    ids = set()
    names = {BYPASS_NAME}
    for index, profile in enumerate(profiles):
        profile_id = profile[CONF_ID]
        name = profile[CONF_NAME]
        if profile_id in ids:
            raise cv.Invalid("Duplicate profile ID", [index, CONF_ID])
        if not name.strip() or "\0" in name or name in names:
            raise cv.Invalid(f"Profile names must be nonempty and unique; {BYPASS_NAME} is reserved", [index, CONF_NAME])
        ids.add(profile_id)
        names.add(name)
        sections = 0
        for filter_index, filter_config in enumerate(profile["filters"]):
            filter_type, cost = FILTER_TYPES[filter_config[CONF_TYPE]]
            if filter_type > 3 and filter_config["gain_db"] != 0:
                raise cv.Invalid("This filter type does not use gain", [index, "filters", filter_index, "gain_db"])
            if filter_type > 5 and "q" in filter_config:
                raise cv.Invalid("This filter type has a fixed Q", [index, "filters", filter_index, "q"])
            gain = struct.unpack("<f", struct.pack("<f", filter_config["gain_db"]))[0]
            if filter_type > 3 or abs(gain) >= MIN_GAIN_DB:
                sections += cost
        if sections > 16:
            raise cv.Invalid("XMOS supports at most 16 biquad sections", [index, "filters"])
    return profiles


FILTER_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_TYPE): cv.one_of(*FILTER_TYPES),
        cv.Required("frequency_hz"): finite_range(20, 20000),
        cv.Optional("gain_db", default=0): finite_range(-30, 12),
        cv.Optional("q"): finite_range(0.1, 10),
    }
)

PROFILE_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_ID): cv.All(cv.string_strict, validate_id),
        cv.Required(CONF_NAME): cv.string_strict,
        cv.Optional("preamp_db", default=0): finite_range(-24, 12),
        cv.Optional("limiter", default={}): cv.Schema(
            {
                cv.Optional("threshold_db", default=-1): finite_range(-12, 0),
                cv.Optional("attack_ms", default=1): finite_range(0.1, 100),
                cv.Optional("release_ms", default=100): finite_range(5, 5000),
            }
        ),
        cv.Required("filters"): cv.All(cv.ensure_list(FILTER_SCHEMA), cv.Length(max=14)),
    }
)

SPEAKER_EQ_SCHEMA = cv.Schema(
    {cv.Required(CONF_PROFILES): cv.All(cv.ensure_list(PROFILE_SCHEMA), cv.Length(min=1), validate_profiles)}
)


def profile_declarations(parent_id, profiles: list[dict]):
    records = []
    for index, profile in enumerate(profiles):
        filters = profile["filters"]
        filters_name = f"{parent_id}_eq_filters_{index}"
        if filters:
            entries = [
                cg.ArrayInitializer(
                    FILTER_TYPES[item[CONF_TYPE]][0],
                    item["frequency_hz"],
                    item["gain_db"],
                    item.get("q", 0.707) if FILTER_TYPES[item[CONF_TYPE]][0] <= 5 else 0,
                )
                for item in filters
            ]
            initializer = cg.ArrayInitializer(*entries, multiline=True)
            yield f"static constexpr esphome::satellite1::EqFilter {filters_name}[] = {initializer};"
        limiter = profile["limiter"]
        records.append(
            cg.ArrayInitializer(
                profile[CONF_ID],
                profile["preamp_db"],
                limiter["threshold_db"],
                limiter["attack_ms"],
                limiter["release_ms"],
                cg.RawExpression(filters_name if filters else "nullptr"),
                len(filters),
            )
        )
    profiles_name = f"{parent_id}_eq_profiles"
    initializer = cg.ArrayInitializer(*records, multiline=True)
    yield f"static constexpr esphome::satellite1::EqProfile {profiles_name}[] = {initializer};"


def register_profiles(parent, parent_id, profiles: list[dict]) -> None:
    cg.add_define("USE_SATELLITE1_SPEAKER_EQ")
    for declaration in profile_declarations(parent_id, profiles):
        cg.add_global(cg.RawStatement(declaration))
    cg.add(parent.set_speaker_eq_profiles(cg.RawExpression(f"{parent_id}_eq_profiles"), len(profiles)))
