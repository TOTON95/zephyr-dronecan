/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef TEST_SENSOR_H_
#define TEST_SENSOR_H_

#include <zephyr/device.h>

// How many times the attributes of the sensor were asked for
unsigned int test_sensor_probes(const struct device *dev);
void test_sensor_reset_probes(const struct device *dev);

#endif // TEST_SENSOR_H_
