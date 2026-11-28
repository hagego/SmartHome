/* SPDX-License-Identifier: MIT */

#include <zephyr/drivers/sensor.h>
#include <zephyr/logging/log.h>

#include "sensor_bme280.h"

/*

BME280 VCC  -> 3.3V
BME280 GND  -> GND
BME280 SDA  -> XIAO D4
BME280 SCL  -> XIAO D5

*/

LOG_MODULE_DECLARE(bthome_ext, LOG_LEVEL_INF);

#if DT_HAS_COMPAT_STATUS_OKAY(bosch_bme280)
static const struct device *bme280_dev = DEVICE_DT_GET_ONE(bosch_bme280);
#else
static const struct device *bme280_dev;
#endif

static int32_t sensor_value_to_centi(const struct sensor_value *value)
{
	return value->val1 * 100 + value->val2 / 10000;
}

void measure_bme280(int16_t *temp_bme280_cdegc,int16_t *hum_bme280_centi) {
		struct sensor_value temperature;
	struct sensor_value humidity;
	int32_t temperature_centi = 0;
	uint32_t humidity_centi = 0;
	int ret;

		if (!bme280_dev ) {
		LOG_WRN("bme280_dev not initialized",0);
		return;
	}

	if (!bme280_dev || !device_is_ready(bme280_dev)) {
		LOG_WRN("BME280 is not ready",0);
		return;
	}

	ret = sensor_sample_fetch(bme280_dev);
	if (ret < 0) {
		LOG_WRN("BME280 sample failed: %d", ret);
		return;
	}

	ret = sensor_channel_get(bme280_dev, SENSOR_CHAN_AMBIENT_TEMP, &temperature);
	if (ret == 0) {
		temperature_centi = sensor_value_to_centi(&temperature);
		//bthome_v2_add_temperature(ctx, (int16_t)temperature_centi);
		if (temp_bme280_cdegc) {
			*temp_bme280_cdegc = (int16_t)temperature_centi;
		}	
	}

	ret = sensor_channel_get(bme280_dev, SENSOR_CHAN_HUMIDITY, &humidity);
	LOG_INF("BME280 humidity read: ret=%d val1=%d val2=%d", ret, humidity.val1, humidity.val2);
	if (ret == 0) {
		humidity_centi = (uint32_t)sensor_value_to_centi(&humidity);
		//bthome_v2_add_humidity(ctx, (uint16_t)humidity_centi);
		if (hum_bme280_centi) {
			*hum_bme280_centi = (int16_t)humidity_centi;
		}
	}


	LOG_INF("BME280: %d.%02d C, %d.%02d %%",
		(int)(temperature_centi / 100), (int)(temperature_centi % 100),
		(int)(humidity_centi / 100), (int)(humidity_centi % 100));
}

