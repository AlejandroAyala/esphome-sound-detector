"""tone_detector: acoustic detector for sustained tones (intercom doorbell).

This file defines:
  - the YAML schema (which options `tone_detector:` accepts and how they are validated),
  - the "codegen": translates the YAML into C++ calls that run at boot,
  - the `tone_detector.start_learning` action and the `tone_detector.is_learning` condition.

All entities (binary_sensor, sensor, button, number) are nested in the same
block, so everything about the detector lives in one place in the YAML.
"""

from esphome import automation
from esphome.automation import maybe_simple_id
import esphome.codegen as cg
from esphome.components import binary_sensor, button, microphone, number, sensor
import esphome.config_validation as cv
from esphome.const import (
    CONF_ID,
    CONF_INITIAL_VALUE,
    CONF_MICROPHONE,
    CONF_TRIGGER_ID,
    DEVICE_CLASS_FREQUENCY,
    ENTITY_CATEGORY_CONFIG,
    STATE_CLASS_MEASUREMENT,
    UNIT_HERTZ,
)

CODEOWNERS = []
DEPENDENCIES = ["esp32", "microphone"]
# Platforms we use internally; AUTO_LOAD pulls them in even if the YAML has,
# for example, no other `number:`.
AUTO_LOAD = ["binary_sensor", "sensor", "number", "button", "ring_buffer"]

tone_detector_ns = cg.esphome_ns.namespace("tone_detector")
ToneDetector = tone_detector_ns.class_("ToneDetector", cg.Component)
ToneDetectorNumber = tone_detector_ns.class_(
    "ToneDetectorNumber", number.Number, cg.Parented.template(ToneDetector)
)
ToneDetectorLearnButton = tone_detector_ns.class_(
    "ToneDetectorLearnButton", button.Button, cg.Parented.template(ToneDetector)
)
ModeChangeTrigger = tone_detector_ns.class_(
    "ModeChangeTrigger", automation.Trigger.template()
)
LearnedTrigger = tone_detector_ns.class_(
    "LearnedTrigger", automation.Trigger.template(cg.float_)
)
Param = tone_detector_ns.enum("Param", is_class=True)

CONF_MIN_FREQUENCY = "min_frequency"
CONF_MAX_FREQUENCY = "max_frequency"
CONF_COOLDOWN = "cooldown"
CONF_HOLD_TIME = "hold_time"
CONF_LEARN_TIMEOUT = "learn_timeout"
CONF_WARMUP_BLOCKS = "warmup_blocks"
CONF_DETECTED = "detected"
CONF_LEARNED_FREQUENCY = "learned_frequency"
CONF_LEARN = "learn"
CONF_ON_MODE_CHANGE = "on_mode_change"
CONF_ON_LEARNED = "on_learned"

SAMPLE_RATE = 16000  # the algorithm is tuned for 16 kHz / 1024-sample blocks

# Live-tunable parameters: YAML key -> (C++ enum, min, max, step, initial, unit, icon)
# The "initial" value matches DetectorParams in tone_dsp.h (it's the one in
# effect when the entity isn't declared in the YAML).
NUMBERS = {
    "min_tonality": (Param.MIN_TONALITY, 0.05, 0.95, 0.01, 0.35, cv.UNDEFINED, "mdi:tune-vertical"),
    "volume_factor": (Param.VOLUME_FACTOR, 1.5, 20.0, 0.5, 4.0, "x", "mdi:volume-high"),
    "frequency_tolerance": (Param.FREQ_TOLERANCE, 5.0, 200.0, 5.0, 40.0, UNIT_HERTZ, "mdi:arrow-expand-horizontal"),
    "hits_required": (Param.HITS_REQUIRED, 2, 24, 1, 8, cv.UNDEFINED, "mdi:counter"),
}


def _number_schema(spec):
    _, min_v, max_v, _, initial, unit, icon = spec
    return number.number_schema(
        ToneDetectorNumber,
        entity_category=ENTITY_CATEGORY_CONFIG,
        unit_of_measurement=unit,
        icon=icon,
    ).extend(
        {
            cv.Optional(CONF_INITIAL_VALUE, default=initial): cv.float_range(
                min=min_v, max=max_v
            ),
        }
    )


def _validate_range(config):
    if config[CONF_MIN_FREQUENCY] >= config[CONF_MAX_FREQUENCY]:
        raise cv.Invalid(f"{CONF_MIN_FREQUENCY} must be lower than {CONF_MAX_FREQUENCY}")
    if config[CONF_MAX_FREQUENCY] >= SAMPLE_RATE / 2:
        raise cv.Invalid(f"{CONF_MAX_FREQUENCY} must be lower than {SAMPLE_RATE // 2} Hz (Nyquist)")
    return config


CONFIG_SCHEMA = cv.All(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(ToneDetector),
            # The source requests 16 bit / 1 channel; MicrophoneSource converts
            # from the I2S's 32 bit and applies `gain_factor` if configured.
            cv.Optional(CONF_MICROPHONE, default={}): microphone.microphone_source_schema(
                min_bits_per_sample=16,
                max_bits_per_sample=16,
                min_channels=1,
                max_channels=1,
            ),
            cv.Optional(CONF_MIN_FREQUENCY, default="300Hz"): cv.frequency,
            cv.Optional(CONF_MAX_FREQUENCY, default="4000Hz"): cv.frequency,
            cv.Optional(CONF_COOLDOWN, default="30s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_HOLD_TIME, default="5s"): cv.positive_time_period_milliseconds,
            # 0s = no timeout.
            cv.Optional(CONF_LEARN_TIMEOUT, default="120s"): cv.positive_time_period_milliseconds,
            cv.Optional(CONF_WARMUP_BLOCKS, default=16): cv.int_range(min=0, max=200),
            cv.Optional(CONF_DETECTED): binary_sensor.binary_sensor_schema(
                icon="mdi:doorbell",
            ),
            cv.Optional(CONF_LEARNED_FREQUENCY): sensor.sensor_schema(
                unit_of_measurement=UNIT_HERTZ,
                device_class=DEVICE_CLASS_FREQUENCY,
                state_class=STATE_CLASS_MEASUREMENT,
                accuracy_decimals=1,
                icon="mdi:sine-wave",
            ),
            cv.Optional(CONF_LEARN): button.button_schema(
                ToneDetectorLearnButton,
                icon="mdi:school",
            ),
            **{cv.Optional(key): _number_schema(spec) for key, spec in NUMBERS.items()},
            cv.Optional(CONF_ON_MODE_CHANGE): automation.validate_automation(
                {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(ModeChangeTrigger)}
            ),
            cv.Optional(CONF_ON_LEARNED): automation.validate_automation(
                {cv.GenerateID(CONF_TRIGGER_ID): cv.declare_id(LearnedTrigger)}
            ),
        }
    ).extend(cv.COMPONENT_SCHEMA),
    _validate_range,
)

# Final validation (with the full config): the microphone must run at 16 kHz.
FINAL_VALIDATE_SCHEMA = cv.Schema(
    {
        cv.Required(CONF_MICROPHONE): microphone.final_validate_microphone_source_schema(
            "tone_detector", sample_rate=SAMPLE_RATE
        ),
    },
    extra=cv.ALLOW_EXTRA,
)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    mic_source = await microphone.microphone_source_to_code(config[CONF_MICROPHONE])
    cg.add(var.set_microphone_source(mic_source))

    cg.add(var.set_frequency_range(config[CONF_MIN_FREQUENCY], config[CONF_MAX_FREQUENCY]))
    cg.add(var.set_cooldown(config[CONF_COOLDOWN]))
    cg.add(var.set_hold_time(config[CONF_HOLD_TIME]))
    cg.add(var.set_learn_timeout(config[CONF_LEARN_TIMEOUT]))
    cg.add(var.set_warmup_blocks(config[CONF_WARMUP_BLOCKS]))

    if conf := config.get(CONF_DETECTED):
        bs = await binary_sensor.new_binary_sensor(conf)
        cg.add(var.set_detected_binary_sensor(bs))

    if conf := config.get(CONF_LEARNED_FREQUENCY):
        sens = await sensor.new_sensor(conf)
        cg.add(var.set_learned_frequency_sensor(sens))

    if conf := config.get(CONF_LEARN):
        btn = await button.new_button(conf)
        await cg.register_parented(btn, var)

    for key, (param, min_v, max_v, step, _, _, _) in NUMBERS.items():
        if conf := config.get(key):
            num = await number.new_number(conf, min_value=min_v, max_value=max_v, step=step)
            await cg.register_parented(num, var)
            cg.add(num.set_param(param))
            cg.add(num.set_initial_value(conf[CONF_INITIAL_VALUE]))
            cg.add(var.add_number(num))

    for conf in config.get(CONF_ON_MODE_CHANGE, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [], conf)

    for conf in config.get(CONF_ON_LEARNED, []):
        trigger = cg.new_Pvariable(conf[CONF_TRIGGER_ID], var)
        await automation.build_automation(trigger, [(cg.float_, "frequency")], conf)


# --- Actions / conditions for use in YAML ---------------------------------
#   - tone_detector.start_learning: detector
#   - condition: tone_detector.is_learning: detector
_ACTION_SCHEMA = maybe_simple_id({cv.GenerateID(): cv.use_id(ToneDetector)})

automation.register_apply_action(
    "tone_detector.start_learning", _ACTION_SCHEMA, automation.ApplyCall("start_learning()")
)
automation.register_apply_condition(
    "tone_detector.is_learning", _ACTION_SCHEMA, "is_learning()"
)
