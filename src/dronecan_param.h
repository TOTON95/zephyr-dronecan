/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// The parameters of a DroneCAN node, built from the devicetree during build time.

#ifndef ZEPHYR_MODULES_DRONECAN_DRONECAN_PARAM_H_
#define ZEPHYR_MODULES_DRONECAN_DRONECAN_PARAM_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>

// Names of up to 92 characters
#define DRONECAN_PARAM_NAME_MAX 92

enum dronecan_param_type {
	DRONECAN_PARAM_INTEGER,
	DRONECAN_PARAM_REAL,
	DRONECAN_PARAM_BOOLEAN,
	DRONECAN_PARAM_STRING,
};

// This is one parameter that the devicetree can give. A sensor attr when sensor is
// set, otherwise an extra parameter that keeps its own value.
struct dronecan_param {
	const char *name;
	uint8_t type;
	bool listed; // attr in dt, a failed probe is a warning
	bool read_only;
	bool has_min;
	bool has_max;
	const struct device *sensor;
	enum sensor_channel chan;
	enum sensor_attribute attr;
	struct sensor_value def, min, max; // only for extra params
};

// Probe the candidates of a node and build the list of parameters it has.
// Sensor attrs that are not answered are left out, including repeated names.
// Must be called before others.
int dronecan_param_init(const struct device *dev);

// Number of parameters, starting from 0 and in the order of the dt
uint16_t dronecan_param_count(const struct device *dev);

// The parameter at an index, or NULL. The default is the value found at init for
// a sensor attr, the one in the dt for an extra parameter.
const struct dronecan_param *dronecan_param_get(const struct device *dev,
						uint16_t index,
						struct sensor_value *def);

// The index of a parameter, or -ENOENT
int dronecan_param_find(const struct device *dev, const char *name);

// Current value of the parameter at an index, a sensor attr is read from the driver
int dronecan_param_read(const struct device *dev, uint16_t index, struct sensor_value *val);

int dronecan_param_read_string(const struct device *dev, uint16_t index, char *buf, size_t size);

// Set the parameter at an index: a sensor attr in its driver, which may round or refuse it, an
// extra one within its limits (-ERANGE). Read it back afterwards.
int dronecan_param_write(const struct device *dev, uint16_t index, const struct sensor_value *val);

// GetSet: registered with the node, and the sensors are probed when the node first starts
int dronecan_param_register(const struct device *dev);
int dronecan_param_start(const struct device *dev);

// Saved values: save keeps the ones that differ from their default, erase goes back to the defaults
int dronecan_param_load(const struct device *dev);
int dronecan_param_save(const struct device *dev);
int dronecan_param_erase(const struct device *dev);

#endif // ZEPHYR_MODULES_DRONECAN_DRONECAN_PARAM_H_
