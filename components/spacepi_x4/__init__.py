import esphome.codegen as cg
import esphome.config_validation as cv
from esphome.components import uart
from esphome.const import CONF_ID

CODEOWNERS = []
DEPENDENCIES = ["uart"]
DOMAIN = "spacepi_x4"

CONF_HMI_UART = "hmi_uart"
CONF_MCU_UART = "mcu_uart"
CONF_RELAY_MCU_TO_HMI = "relay_mcu_to_hmi"
CONF_MAX_TEMP = "max_temp"

spacepi_x4_ns = cg.esphome_ns.namespace("spacepi_x4")
SpacePiX4 = spacepi_x4_ns.class_("SpacePiX4", cg.Component)

CONFIG_SCHEMA = cv.Schema(
    {
        cv.GenerateID(): cv.declare_id(SpacePiX4),
        cv.Required(CONF_HMI_UART): cv.use_id(uart.UARTComponent),
        cv.Required(CONF_MCU_UART): cv.use_id(uart.UARTComponent),
        cv.Optional(CONF_RELAY_MCU_TO_HMI, default=False): cv.boolean,
        cv.Optional(CONF_MAX_TEMP, default=90): cv.int_range(min=45, max=95),
    }
).extend(cv.COMPONENT_SCHEMA)


async def to_code(config):
    var = cg.new_Pvariable(config[CONF_ID])
    await cg.register_component(var, config)

    hmi_uart = await cg.get_variable(config[CONF_HMI_UART])
    mcu_uart = await cg.get_variable(config[CONF_MCU_UART])
    cg.add(var.set_uarts(hmi_uart, mcu_uart))
    cg.add(var.set_relay_mcu_to_hmi(config[CONF_RELAY_MCU_TO_HMI]))
    cg.add(var.set_max_temp(config[CONF_MAX_TEMP]))
