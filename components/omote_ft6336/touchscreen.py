import esphome.codegen as cg
from esphome.components import i2c, touchscreen
import esphome.config_validation as cv
from esphome.const import CONF_ID, CONF_THRESHOLD
from esphome.types import ConfigType

CODEOWNERS = ["@arankwende"]
DEPENDENCIES = ["i2c"]

omote_ft6336_ns = cg.esphome_ns.namespace("omote_ft6336")
OmoteFT6336Touchscreen = omote_ft6336_ns.class_(
    "OmoteFT6336Touchscreen",
    touchscreen.Touchscreen,
    i2c.I2CDevice,
)

CONFIG_SCHEMA = touchscreen.TOUCHSCREEN_SCHEMA.extend(
    cv.Schema(
        {
            cv.GenerateID(): cv.declare_id(OmoteFT6336Touchscreen),
            cv.Optional(CONF_THRESHOLD, default=22): cv.uint8_t,
        }
    ).extend(i2c.i2c_device_schema(0x38))
)


async def to_code(config: ConfigType) -> None:
    var = cg.new_Pvariable(config[CONF_ID])
    await touchscreen.register_touchscreen(var, config)
    await i2c.register_i2c_device(var, config)
    cg.add(var.set_threshold(config[CONF_THRESHOLD]))
