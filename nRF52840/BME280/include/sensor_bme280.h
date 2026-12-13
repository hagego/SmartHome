/* SPDX-License-Identifier: MIT */

#ifndef SENSOR_BME280_H_
#define SENSOR_BME280_H_

#include <bthome_v2/bthome_v2.h>

void measure_bme280(int16_t *temp_bme280_cdegc,int16_t *hum_bme280_centi);

#endif