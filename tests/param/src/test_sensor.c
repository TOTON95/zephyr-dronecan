/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// A sensor that only has attributes. Like the icm4268x driver, an "imu" answers -EINVAL for what
// it does not have, and a "none" has nothing.

#define DT_DRV_COMPAT vnd_dronecan_test_sensor

#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/kernel.h>

#include "test_sensor.h"

struct test_sensor_config {
	bool imu;
};

struct test_sensor_data {
	atomic_t probes;
	struct sensor_value sampling[2]; // accelerometer, gyroscope
	struct sensor_value full_scale[2];
};

static int slot(enum sensor_channel chan)
{
	switch (chan) {
	case SENSOR_CHAN_ACCEL_XYZ:
		return 0;
	case SENSOR_CHAN_GYRO_XYZ:
		return 1;
	default:
		return -1;
	}
}

static int test_sensor_attr_get(const struct device *dev, enum sensor_channel chan,
				enum sensor_attribute attr, struct sensor_value *val)
{
	const struct test_sensor_config *cfg = dev->config;
	struct test_sensor_data *data = dev->data;
	int s = slot(chan);

	atomic_inc(&data->probes);
	if (!cfg->imu) {
		return -ENOTSUP;
	}
	if (s < 0) {
		return -EINVAL;
	}

	switch (attr) {
	case SENSOR_ATTR_SAMPLING_FREQUENCY:
		*val = data->sampling[s];
		return 0;
	case SENSOR_ATTR_FULL_SCALE:
		*val = data->full_scale[s];
		return 0;
	default:
		return -EINVAL;
	}
}

static int test_sensor_attr_set(const struct device *dev, enum sensor_channel chan,
				enum sensor_attribute attr, const struct sensor_value *val)
{
	const struct test_sensor_config *cfg = dev->config;
	struct test_sensor_data *data = dev->data;
	int s = slot(chan);

	if (!cfg->imu) {
		return -ENOTSUP;
	}
	if (s < 0) {
		return -EINVAL;
	}

	switch (attr) {
	case SENSOR_ATTR_SAMPLING_FREQUENCY:
		data->sampling[s] = *val;
		return 0;
	case SENSOR_ATTR_FULL_SCALE:
		data->full_scale[s] = *val;
		return 0;
	default:
		return -EINVAL;
	}
}

static int test_sensor_init(const struct device *dev)
{
	struct test_sensor_data *data = dev->data;

	data->sampling[0] = (struct sensor_value){100, 0};
	data->sampling[1] = (struct sensor_value){200, 0};
	data->full_scale[0] = (struct sensor_value){157, 0};
	data->full_scale[1] = (struct sensor_value){35, 0};
	return 0;
}

static DEVICE_API(sensor, test_sensor_api) = {
	.attr_get = test_sensor_attr_get,
	.attr_set = test_sensor_attr_set,
};

unsigned int test_sensor_probes(const struct device *dev)
{
	struct test_sensor_data *data = dev->data;

	return atomic_get(&data->probes);
}

void test_sensor_reset_probes(const struct device *dev)
{
	struct test_sensor_data *data = dev->data;

	atomic_set(&data->probes, 0);
}

#define TEST_SENSOR_DEFINE(n)                                                                      \
	static const struct test_sensor_config test_sensor_config_##n = {                          \
		.imu = DT_INST_ENUM_IDX(n, kind) == 0,                                             \
	};                                                                                         \
	static struct test_sensor_data test_sensor_data_##n;                                       \
	SENSOR_DEVICE_DT_INST_DEFINE(n, test_sensor_init, NULL, &test_sensor_data_##n,             \
				     &test_sensor_config_##n, POST_KERNEL,                         \
				     CONFIG_SENSOR_INIT_PRIORITY, &test_sensor_api);

DT_INST_FOREACH_STATUS_OKAY(TEST_SENSOR_DEFINE)
