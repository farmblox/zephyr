#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/lora.h>
#include <zephyr/logging/log.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/pm/device.h>

#include "ral.h"

#include "ralf_sx126x.h"
#include "ral_sx126x_bsp.h"
#include "sx126x_hal.h"
#include "sx126x.h"

#include <stm32wlxx_ll_exti.h>
#include <stm32wlxx_ll_pwr.h>
#include <stm32wlxx_ll_rcc.h>

#include "lbm_common.h"
#include <zephyr/lora_lbm/lora_basics_modem_transceiver.h>

#define DT_DRV_COMPAT st_stm32wl_subghz_radio

#define SX1261_TX_PWR_MAX 5 // should be +22
#define SX1261_TX_PWR_MIN -17

/* Copied from LBM sx126x.c */
enum sx126x_commands {
	/* Operational Modes Functions */
	SX126X_SET_SLEEP = 0x84,
	SX126X_SET_STANDBY = 0x80,
	SX126X_SET_FS = 0xC1,
	SX126X_SET_TX = 0x83,
	SX126X_SET_RX = 0x82,
	SX126X_SET_STOP_TIMER_ON_PREAMBLE = 0x9F,
	SX126X_SET_RX_DUTY_CYCLE = 0x94,
	SX126X_SET_CAD = 0xC5,
	SX126X_SET_TX_CONTINUOUS_WAVE = 0xD1,
	SX126X_SET_TX_INFINITE_PREAMBLE = 0xD2,
	SX126X_SET_REGULATOR_MODE = 0x96,
	SX126X_CALIBRATE = 0x89,
	SX126X_CALIBRATE_IMAGE = 0x98,
	SX126X_SET_PA_CFG = 0x95,
	SX126X_SET_RX_TX_FALLBACK_MODE = 0x93,
	/* Registers and buffer Access */
	SX126X_WRITE_REGISTER = 0x0D,
	SX126X_READ_REGISTER = 0x1D,
	SX126X_WRITE_BUFFER = 0x0E,
	SX126X_READ_BUFFER = 0x1E,
	/* DIO and IRQ Control Functions */
	SX126X_SET_DIO_IRQ_PARAMS = 0x08,
	SX126X_GET_IRQ_STATUS = 0x12,
	SX126X_CLR_IRQ_STATUS = 0x02,
	SX126X_SET_DIO2_AS_RF_SWITCH_CTRL = 0x9D,
	SX126X_SET_DIO3_AS_TCXO_CTRL = 0x97,
	/* RF Modulation and Packet-Related Functions */
	SX126X_SET_RF_FREQUENCY = 0x86,
	SX126X_SET_PKT_TYPE = 0x8A,
	SX126X_GET_PKT_TYPE = 0x11,
	SX126X_SET_TX_PARAMS = 0x8E,
	SX126X_SET_MODULATION_PARAMS = 0x8B,
	SX126X_SET_PKT_PARAMS = 0x8C,
	SX126X_SET_CAD_PARAMS = 0x88,
	SX126X_SET_BUFFER_BASE_ADDRESS = 0x8F,
	SX126X_SET_LORA_SYMB_NUM_TIMEOUT = 0xA0,
	/* Communication Status Information */
	SX126X_GET_STATUS = 0xC0,
	SX126X_GET_RX_BUFFER_STATUS = 0x13,
	SX126X_GET_PKT_STATUS = 0x14,
	SX126X_GET_RSSI_INST = 0x15,
	SX126X_GET_STATS = 0x10,
	SX126X_RESET_STATS = 0x00,
	/* Miscellaneous */
	SX126X_GET_DEVICE_ERRORS = 0x17,
	SX126X_CLR_DEVICE_ERRORS = 0x07,
};

struct lbm_sx126x_config {
	struct lbm_lora_config_common lbm_common;
	struct spi_dt_spec spi;
	int dio3_tcxo_startup_delay_ms;
	uint8_t dio3_tcxo_voltage;
	bool dio2_rf_switch;
	bool rx_boosted;
};

struct lbm_sx126x_data {
	struct lbm_lora_data_common lbm_common;
	const struct device *dev;
	// struct gpio_callback dio1_callback;
	bool asleep;
};

// LOG_MODULE_DECLARE(lbm_driver, CONFIG_LORA_LOG_LEVEL);
LOG_MODULE_DECLARE(lbm_driver, LOG_LEVEL_DBG);

static bool sx126x_is_busy(const struct device *dev)
{
	// const struct lbm_sx126x_config *config = dev->config;

	return LL_PWR_IsActiveFlag_RFBUSY();
}

static int sx126x_wait_device_ready(const struct device *dev, k_timeout_t timeout)
{
	k_timepoint_t expiry = sys_timepoint_calc(timeout);

	do {
		if (!sx126x_is_busy(dev)) {
			return 0;
		}
		k_sleep(K_MSEC(1));
	} while (!sys_timepoint_expired(expiry));
	return -EAGAIN;
}

static int sx126x_ensure_device_ready(const struct device *dev, k_timeout_t timeout)
{
	const struct lbm_sx126x_config *config = dev->config;
	struct lbm_sx126x_data *data = dev->data;
	uint8_t get_status_cmd[2] = {SX126X_GET_STATUS, 0xFF};
	const struct spi_buf tx_bufs[] = {
		{
			.buf = (void *)get_status_cmd,
			.len = sizeof(get_status_cmd),
		},
	};
	const struct spi_buf_set tx_buf_set = {tx_bufs, .count = ARRAY_SIZE(tx_bufs)};
	int ret;

	if (data->asleep) {
		LOG_DBG("SLEEP -> ACTIVE");

		// Reenable IRQ
		NVIC_ClearPendingIRQ(DT_INST_IRQN(0));
		irq_enable(DT_INST_IRQN(0));

		/* Re-enable the DIO1 interrupt */
		// gpio_pin_interrupt_configure_dt(&config->dio1, GPIO_INT_EDGE_TO_ACTIVE);
		/* DO NOT USE sx126x_get_status as this will result in recursion */
		ret = spi_write_dt(&config->spi, &tx_buf_set);
		LOG_DBG("spi_write_dt returned %d", ret);
		if (ret) {
			return ret;
		}
	}
	ret = sx126x_wait_device_ready(dev, timeout);
	data->asleep = false;
	return ret;
}

sx126x_hal_status_t sx126x_hal_write(const void *context, const uint8_t *command,
				     const uint16_t command_length, const uint8_t *data,
				     const uint16_t data_length)
{
	const struct device *dev = context;
	const struct lbm_sx126x_config *config = dev->config;
	struct lbm_sx126x_data *dev_data = dev->data;
	const struct spi_buf tx_bufs[] = {
		{
			.buf = (void *)command,
			.len = command_length,
		},
		{
			.buf = (void *)data,
			.len = data_length,
		},
	};
	const struct spi_buf_set tx_buf_set = {tx_bufs, .count = ARRAY_SIZE(tx_bufs)};
	int ret;

	LOG_DBG("CMD[0]=0x%02x CMD_LEN=%d DATA_LEN=%d", command[0], command_length, data_length);

	ret = sx126x_ensure_device_ready(dev, K_SECONDS(1));
	if (ret) {
		return SX126X_HAL_STATUS_ERROR;
	}

	ret = spi_write_dt(&config->spi, &tx_buf_set);
	if (ret) {
		return SX126X_HAL_STATUS_ERROR;
	}

	if (command[0] == SX126X_SET_SLEEP) {
		LOG_DBG("ACTIVE -> SLEEP");
		/* Disable the DIO1 interrupt to save power */
		// (void)gpio_pin_interrupt_configure_dt(&config->dio1, GPIO_INT_DISABLE);
		irq_disable(DT_INST_IRQN(0));
		dev_data->asleep = true;
		/* Wait for sleep to take effect */
		k_sleep(K_MSEC(1));
	}

	return SX126X_HAL_STATUS_OK;
}

sx126x_hal_status_t sx126x_hal_read(const void *context, const uint8_t *command,
				    const uint16_t command_length, uint8_t *data,
				    const uint16_t data_length)
{
	const struct device *dev = context;
	const struct lbm_sx126x_config *config = dev->config;
	const struct spi_buf tx_bufs[] = {
		{
			.buf = (uint8_t *)command,
			.len = command_length,
		},
		{
			.buf = NULL,
			.len = data_length,
		},
	};
	const struct spi_buf rx_bufs[] = {
		{
			.buf = NULL,
			.len = command_length,
		},
		{
			.buf = data,
			.len = data_length,
		},
	};
	const struct spi_buf_set tx_buf_set = {.buffers = tx_bufs, .count = ARRAY_SIZE(tx_bufs)};
	const struct spi_buf_set rx_buf_set = {.buffers = rx_bufs, .count = ARRAY_SIZE(rx_bufs)};
	int ret;

	LOG_DBG("CMD[0]=0x%02x DATA_LEN=%d", command[0], data_length);

	ret = sx126x_ensure_device_ready(dev, K_SECONDS(1));
	if (ret) {
		return SX126X_HAL_STATUS_ERROR;
	}

	ret = spi_transceive_dt(&config->spi, &tx_buf_set, &rx_buf_set);
	if (ret) {
		return SX126X_HAL_STATUS_ERROR;
	}
	return SX126X_HAL_STATUS_OK;
}

sx126x_hal_status_t sx126x_hal_reset(const void *context)
{
	LOG_DBG("");

	// gpio_pin_set_dt(&config->reset, 1);
	// k_sleep(K_MSEC(20));
	// gpio_pin_set_dt(&config->reset, 0);
	// k_sleep(K_MSEC(10));

	LL_RCC_RF_EnableReset();
	k_sleep(K_MSEC(20));
	LL_RCC_RF_DisableReset();
	k_sleep(K_MSEC(10));

	return SX126X_HAL_STATUS_OK;
}

sx126x_hal_status_t sx126x_hal_wakeup(const void *context)
{
	const struct device *dev = context;
	int ret;

	LOG_DBG("");

	ret = sx126x_ensure_device_ready(dev, K_SECONDS(1));
	if (ret) {
		return SX126X_HAL_STATUS_ERROR;
	}
	return SX126X_HAL_STATUS_OK;
}

void ral_sx126x_bsp_get_reg_mode(const void *context, sx126x_reg_mod_t *reg_mode)
{
	/* Not currently described in devicetree */
	*reg_mode = SX126X_REG_MODE_DCDC;
}

void ral_sx126x_bsp_get_rf_switch_cfg(const void *context, bool *dio2_is_set_as_rf_switch)
{
	const struct device *dev = context;
	const struct lbm_sx126x_config *config = dev->config;

	*dio2_is_set_as_rf_switch = config->dio2_rf_switch;
}

void ral_sx126x_bsp_get_tx_cfg(const void *context,
			       const ral_sx126x_bsp_tx_cfg_input_params_t *input_params,
			       ral_sx126x_bsp_tx_cfg_output_params_t *output_params)

{
	int16_t power = input_params->system_output_pwr_in_dbm;

	output_params->pa_ramp_time = SX126X_RAMP_40_US;
	output_params->pa_cfg.pa_lut = 0x01;

	// There's something about errata that should go here

	power = CLAMP(power, SX1261_TX_PWR_MIN, SX1261_TX_PWR_MAX);
	output_params->pa_cfg.device_sel = 0x01;
	output_params->chip_output_pwr_in_dbm_configured = power;
	output_params->chip_output_pwr_in_dbm_expected = power;
	if (power == 15) {
		output_params->chip_output_pwr_in_dbm_configured = 14;
		output_params->pa_cfg.pa_duty_cycle = 0x06;
	} else {
		output_params->pa_cfg.pa_duty_cycle = 0x04;
	}

	// if (config->variant == VARIANT_SX1261) {
	// 	power = CLAMP(power, SX1261_TX_PWR_MIN, SX1261_TX_PWR_MAX);
	// 	output_params->pa_cfg.device_sel = 0x01;
	// 	output_params->chip_output_pwr_in_dbm_configured = power;
	// 	output_params->chip_output_pwr_in_dbm_expected = power;
	// 	if (power == 15) {
	// 		output_params->chip_output_pwr_in_dbm_configured = 14;
	// 		output_params->pa_cfg.pa_duty_cycle = 0x06;
	// 	} else {
	// 		output_params->pa_cfg.pa_duty_cycle = 0x04;
	// 	}
	// } else {
	// 	power = CLAMP(power, SX1262_TX_PWR_MIN, SX1262_TX_PWR_MAX);
	// 	output_params->pa_cfg.device_sel = 0x00;
	// 	output_params->pa_cfg.hp_max = 0x07;
	// 	output_params->pa_cfg.pa_duty_cycle = 0x04;
	// 	output_params->chip_output_pwr_in_dbm_configured = power;
	// 	output_params->chip_output_pwr_in_dbm_expected = power;
	// }
}

uint32_t lora_transceiver_get_tcxo_startup_delay_ms(const struct device *dev)
{
	const struct lbm_sx126x_config *config = dev->config;
	return config->dio3_tcxo_startup_delay_ms;
}

void ral_sx126x_bsp_get_xosc_cfg(const void *context, ral_xosc_cfg_t *xosc_cfg,
				 sx126x_tcxo_ctrl_voltages_t *supply_voltage,
				 uint32_t *startup_time_in_tick)
{
	const struct device *dev = context;
	const struct lbm_sx126x_config *config = dev->config;

	if (config->dio3_tcxo_voltage == UINT8_MAX) {
		*xosc_cfg = RAL_XOSC_CFG_XTAL;
	} else {
		*xosc_cfg = RAL_XOSC_CFG_TCXO_RADIO_CTRL;
		*supply_voltage = config->dio3_tcxo_voltage;
		/* From datasheet: 1 tick = 15.625 us = 65536 Hz */
		*startup_time_in_tick = z_tmcvt_32(config->dio3_tcxo_startup_delay_ms, Z_HZ_ms,
						   65536, true, true, false);
	}
}

void ral_sx126x_bsp_get_trim_cap(const void *context, uint8_t *trimming_cap_xta,
				 uint8_t *trimming_cap_xtb)
{
	/* Do nothing, let the driver choose the default values */
}

void ral_sx126x_bsp_get_rx_boost_cfg(const void *context, bool *rx_boost_is_activated)
{
	const struct device *dev = context;
	const struct lbm_sx126x_config *config = dev->config;

	*rx_boost_is_activated = config->rx_boosted;
}

void ral_sx126x_bsp_get_ocp_value(const void *context, uint8_t *ocp_in_step_of_2_5_ma)
{
	/* Do nothing, let the driver choose the default values */
}

void ral_sx126x_bsp_get_lora_cad_det_peak(const void *context, ral_lora_sf_t sf, ral_lora_bw_t bw,
					  ral_lora_cad_symbs_t nb_symbol,
					  uint8_t *in_out_cad_det_peak)
{
	/* The DetPeak value set in the sx126x Radio Abstraction Layer is too close to the
	 * sensitivity for BW500 and SF>=9
	 */
	if (bw >= RAL_LORA_BW_500_KHZ) {
		if (sf >= RAL_LORA_SF9) {
			*in_out_cad_det_peak += 11;
		}
	}
}

ral_status_t ral_sx126x_bsp_get_instantaneous_tx_power_consumption(
	const void *context, const ral_sx126x_bsp_tx_cfg_output_params_t *tx_cfg_output_params,
	sx126x_reg_mod_t radio_reg_mode, uint32_t *pwr_consumption_in_ua)
{
	/* Not yet implemented, not relevant for LoRa */
	return RAL_STATUS_UNSUPPORTED_FEATURE;
}

ral_status_t ral_sx126x_bsp_get_instantaneous_gfsk_rx_power_consumption(
	const void *context, sx126x_reg_mod_t radio_reg_mode, bool rx_boosted,
	uint32_t *pwr_consumption_in_ua)
{
	/* Not yet implemented, not relevant for LoRa */
	return RAL_STATUS_UNSUPPORTED_FEATURE;
}

ral_status_t ral_sx126x_bsp_get_instantaneous_lora_rx_power_consumption(
	const void *context, sx126x_reg_mod_t radio_reg_mode, bool rx_boosted,
	uint32_t *pwr_consumption_in_ua)
{
	/* Not yet implemented, not relevant for LoRa */
	return RAL_STATUS_UNSUPPORTED_FEATURE;
}

void lbm_driver_antenna_configure(const struct device *dev, enum lbm_modem_mode mode)
{
	// const struct lbm_sx126x_config *config = dev->config;

	// TODO: No idea what to actually do here!

	/* Antenna / RF switch control */
	// switch (mode) {
	// case MODE_SLEEP:
	// 	lbm_optional_gpio_set_dt(&config->ant_enable, 0);
	// 	lbm_optional_gpio_set_dt(&config->rx_enable, 0);
	// 	lbm_optional_gpio_set_dt(&config->tx_enable, 0);
	// 	break;
	// case MODE_TX:
	// case MODE_CW:
	// 	lbm_optional_gpio_set_dt(&config->rx_enable, 0);
	// 	lbm_optional_gpio_set_dt(&config->tx_enable, 1);
	// 	lbm_optional_gpio_set_dt(&config->ant_enable, 1);
	// 	break;
	// case MODE_RX:
	// case MODE_RX_ASYNC:
	// case MODE_CAD:
	// 	lbm_optional_gpio_set_dt(&config->tx_enable, 0);
	// 	lbm_optional_gpio_set_dt(&config->rx_enable, 1);
	// 	lbm_optional_gpio_set_dt(&config->ant_enable, 1);
	// 	break;
	// }
}

// static void sx126x_dio1_callback(const struct device *dev, struct gpio_callback *cb, uint32_t
// pins)

void lora_transceiver_board_enable_interrupt(const struct device *dev)
{
	ARG_UNUSED(dev);
	irq_enable(DT_INST_IRQN(0));
}

void lora_transceiver_board_disable_interrupt(const struct device *dev)
{
	ARG_UNUSED(dev);
	irq_disable(DT_INST_IRQN(0));
}

void lora_transceiver_board_attach_interrupt(const struct device *dev, event_cb_t cb)
{
	// Not implemented for wl
	ARG_UNUSED(dev);
	ARG_UNUSED(cb);
	LOG_DBG("");
}

static void radio_isr(const struct device *dev)
{
	// TODO: Something else here?
	struct lbm_sx126x_data *data = dev->data;

	LOG_DBG("");

	irq_disable(DT_INST_IRQN(0));

	/* Submit work to process the interrupt immediately */
	k_work_schedule(&data->lbm_common.op_done_work, K_NO_WAIT);
}

static int sx126x_init(const struct device *dev)
{

	LOG_ERR("INIT INIT INIT INIT INIT INIT INIT!!");

	const struct lbm_sx126x_config *config = dev->config;
	ral_status_t status;
	int ret;

	/* Validate hardware is ready */
	if (!spi_is_ready_dt(&config->spi)) {
		LOG_ERR("SPI bus %s not ready", config->spi.bus->name);
		return -ENODEV;
	}

	// /* Setup GPIOs */
	// if (gpio_pin_configure_dt(&config->reset, GPIO_OUTPUT_INACTIVE) ||
	//     gpio_pin_configure_dt(&config->busy, GPIO_INPUT) ||
	//     gpio_pin_configure_dt(&config->dio1, GPIO_INPUT)) {
	// 	LOG_ERR("GPIO configuration failed.");
	// 	return -EIO;
	// }
	// if (config->ant_enable.port) {
	// 	gpio_pin_configure_dt(&config->ant_enable, GPIO_OUTPUT_INACTIVE);
	// }
	// if (config->tx_enable.port) {
	// 	gpio_pin_configure_dt(&config->tx_enable, GPIO_OUTPUT_INACTIVE);
	// }
	// if (config->rx_enable.port) {
	// 	gpio_pin_configure_dt(&config->rx_enable, GPIO_OUTPUT_INACTIVE);
	// }

	/* Configure interrupts */
	// Unneeded, interrupt internal
	// gpio_init_callback(&data->dio1_callback, sx126x_dio1_callback, BIT(config->dio1.pin));
	// if (gpio_add_callback(config->dio1.port, &data->dio1_callback) < 0) {
	// 	LOG_ERR("Could not set GPIO callback for DIO1 interrupt.");
	// 	return -EIO;
	// }

	/* Reset chip on boot */
	status = ral_reset(&config->lbm_common.ralf.ral);
	if (status != RAL_STATUS_OK) {
		LOG_ERR("Reset failure (%d)", status);
		return -EIO;
	}

	/* Wait for chip to be ready */
	ret = sx126x_ensure_device_ready(dev, K_MSEC(100));
	if (ret) {
		LOG_ERR("Failed to return to ready after reset");
		return -EIO;
	}

	// Needs to be removed!
	/* Enable interrupts */
	// Unneeded, interrupt internal
	// gpio_pin_interrupt_configure_dt(&config->dio1, GPIO_INT_EDGE_TO_ACTIVE);

	IRQ_CONNECT(DT_INST_IRQN(0), DT_INST_IRQ(0, priority), radio_isr, DEVICE_DT_INST_GET(0), 0);

	// Not sure we need this?
	LL_EXTI_EnableIT_32_63(LL_EXTI_LINE_44);
	irq_enable(DT_INST_IRQN(0));

	/* Common structure init */
	return lbm_lora_common_init(dev);
}

/*
#define SX126X_DEFINE(node_id)                                                                     \
	static const struct lbm_sx126x_config config_##node_id = {                                 \
		.lbm_common.ralf = RALF_SX126X_INSTANTIATE(DEVICE_DT_GET(node_id)),                \
		.spi = SPI_DT_SPEC_GET(                                                            \
			node_id, SPI_WORD_SET(8) | SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB, 0),      \
		.dio3_tcxo_startup_delay_ms = DT_PROP_OR(node_id, tcxo_power_startup_delay_ms, 0), \
		.dio3_tcxo_voltage = DT_PROP_OR(node_id, dio3_tcxo_voltage, UINT8_MAX),            \
		.dio2_rf_switch = DT_PROP(node_id, dio2_tx_enable),                                \
		.rx_boosted = DT_PROP(node_id, rx_boosted),                                        \
	};                                                                                         \
	static struct lbm_sx126x_data data_##node_id;                                              \
	DEVICE_DT_DEFINE(node_id, sx126x_init, NULL, &data_##node_id, &config_##node_id,           \
			 POST_KERNEL, CONFIG_LORA_INIT_PRIORITY, &lbm_lora_api)

#define SX1261_DEFINE(node_id) SX126X_DEFINE(node_id)

DT_FOREACH_STATUS_OKAY(semtech_sx1261, SX1261_DEFINE);
*/

static const struct lbm_sx126x_config config = {
	.lbm_common.ralf = RALF_SX126X_INSTANTIATE(DEVICE_DT_INST_GET(0)),
	.spi = SPI_DT_SPEC_INST_GET(0, SPI_WORD_SET(8) | SPI_OP_MODE_MASTER | SPI_TRANSFER_MSB, 0),
	.dio3_tcxo_startup_delay_ms = DT_INST_PROP_OR(0, tcxo_power_startup_delay_ms, 0),
	.dio3_tcxo_voltage = DT_INST_PROP_OR(0, dio3_tcxo_voltage, UINT8_MAX),
	.dio2_rf_switch = DT_INST_PROP(0, dio2_tx_enable),
	.rx_boosted = DT_INST_PROP(0, rx_boosted),
};

static struct lbm_sx126x_data data;

DEVICE_DT_INST_DEFINE(0, sx126x_init, NULL, &data, &config, POST_KERNEL, CONFIG_LORA_INIT_PRIORITY,
		      &lbm_lora_api);
