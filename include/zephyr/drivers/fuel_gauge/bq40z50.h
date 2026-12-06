/*
 * Copyright (c) 2026 Bang & Olufsen a/s
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_FUEL_GAUGE_BQ40Z50_H_
#define ZEPHYR_INCLUDE_DRIVERS_FUEL_GAUGE_BQ40Z50_H_

#include <zephyr/drivers/fuel_gauge.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** @brief BQ40Z50 specific properties, read with fuel_gauge_get_buffer_prop() */
enum fuel_gauge_prop_bq40z50 {
	/**
	 * ManufactureDate(), uint16_t: (year - 1980) * 512 + month * 32 + day
	 */
	FUEL_GAUGE_BQ40Z50_MANUFACTURE_DATE = FUEL_GAUGE_CUSTOM_BEGIN,
	/** OperationStatus() flags, uint32_t: BQ40Z50_OPERATION_STATUS_* */
	FUEL_GAUGE_BQ40Z50_OPERATION_STATUS,
};

/** Shutdown triggered via command */
#define BQ40Z50_OPERATION_STATUS_SDM  BIT(16)
/** Charging disabled */
#define BQ40Z50_OPERATION_STATUS_XCHG BIT(14)
/** Initialization after full reset */
#define BQ40Z50_OPERATION_STATUS_INIT BIT(24)

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_FUEL_GAUGE_BQ40Z50_H_ */
