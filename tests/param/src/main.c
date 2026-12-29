/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <dronecan.h>

#include "dronecan_param.h"
#include "test_sensor.h"

static const struct device *const dc = DEVICE_DT_GET(DT_NODELABEL(dronecan0));
static const struct device *const imu0 = DEVICE_DT_GET(DT_NODELABEL(imu0));
static const struct device *const imu1 = DEVICE_DT_GET(DT_NODELABEL(imu1));
static const struct device *const baro0 = DEVICE_DT_GET(DT_NODELABEL(baro0));
static const struct device *const imu2 = DEVICE_DT_GET(DT_NODELABEL(imu2));

// In the order of the devicetree
static const char *const names[] = {
	"imu_a.accel_xyz.sampling_frequency", "imu_a.accel_xyz.full_scale",
	"imu_a.gyro_xyz.sampling_frequency",  "imu_a.gyro_xyz.full_scale",
	"imu_b.accel_xyz.sampling_frequency", "imu_b.accel_xyz.full_scale",
	"TEST_INT",                           "TEST_REAL",
	"TEST_BOOL",
	"imu_c.accel_xyz.sampling_frequency",
	// imu_k lists no channels, so they are those of the known driver
	"imu_k.accel_xyz.sampling_frequency", "imu_k.accel_xyz.full_scale",
	"imu_k.gyro_xyz.sampling_frequency",  "imu_k.gyro_xyz.full_scale",
	"DRONECAN_STACK",
};

static void before(void *fixture)
{
	test_sensor_reset_probes(imu0);
	test_sensor_reset_probes(imu1);
	test_sensor_reset_probes(baro0);
	test_sensor_reset_probes(imu2);
	zassert_ok(dronecan_param_init(dc));
}

ZTEST_SUITE(dronecan_param, NULL, NULL, before, NULL, NULL);

ZTEST(dronecan_param, test_names_and_order)
{
	zassert_equal(dronecan_param_count(dc), ARRAY_SIZE(names));
	for (uint16_t i = 0; i < ARRAY_SIZE(names); i++) {
		const struct dronecan_param *p = dronecan_param_get(dc, i, NULL);

		zassert_not_null(p, "no parameter %u", i);
		zassert_str_equal(p->name, names[i]);
	}
}

ZTEST(dronecan_param, test_types)
{
	zassert_equal(dronecan_param_get(dc, 0, NULL)->type, DRONECAN_PARAM_REAL);
	zassert_equal(dronecan_param_get(dc, 1, NULL)->type, DRONECAN_PARAM_REAL);
	zassert_equal(dronecan_param_get(dc, 6, NULL)->type, DRONECAN_PARAM_INTEGER);
	zassert_equal(dronecan_param_get(dc, 7, NULL)->type, DRONECAN_PARAM_REAL);
	zassert_equal(dronecan_param_get(dc, 8, NULL)->type, DRONECAN_PARAM_BOOLEAN);
}

ZTEST(dronecan_param, test_sensor_defaults_are_what_the_driver_reports)
{
	struct sensor_value def;

	zassert_not_null(dronecan_param_get(dc, 0, &def));
	zassert_equal(def.val1, 100);
	zassert_not_null(dronecan_param_get(dc, 1, &def));
	zassert_equal(def.val1, 157);
	zassert_not_null(dronecan_param_get(dc, 2, &def));
	zassert_equal(def.val1, 200);
	zassert_not_null(dronecan_param_get(dc, 3, &def));
	zassert_equal(def.val1, 35);
}

ZTEST(dronecan_param, test_sensor_parameters_point_at_the_sensor)
{
	const struct dronecan_param *p = dronecan_param_get(dc, 2, NULL);

	zassert_equal(p->sensor, imu0);
	zassert_equal(p->chan, SENSOR_CHAN_GYRO_XYZ);
	zassert_equal(p->attr, SENSOR_ATTR_SAMPLING_FREQUENCY);
	zassert_true(p->listed);

	p = dronecan_param_get(dc, 5, NULL);
	zassert_equal(p->sensor, imu1);
	zassert_equal(p->chan, SENSOR_CHAN_ACCEL_XYZ);
	zassert_equal(p->attr, SENSOR_ATTR_FULL_SCALE);
	zassert_false(p->listed);
}

ZTEST(dronecan_param, test_extra_parameters)
{
	struct sensor_value def;
	const struct dronecan_param *p = dronecan_param_get(dc, 6, &def);

	zassert_is_null(p->sensor);
	zassert_equal(def.val1, 5);
	zassert_true(p->has_min);
	zassert_true(p->has_max);
	zassert_equal(p->min.val1, 0);
	zassert_equal(p->max.val1, 10);

	p = dronecan_param_get(dc, 7, &def);
	zassert_equal(def.val1, 1);
	zassert_equal(def.val2, 500000);
	zassert_false(p->has_min);
	zassert_false(p->has_max);

	p = dronecan_param_get(dc, 8, &def);
	zassert_equal(def.val1, 1);
}

// imu_c lists accel_xyz twice
ZTEST(dronecan_param, test_a_repeated_name_is_kept_once)
{
	zassert_equal(dronecan_param_find(dc, "imu_c.accel_xyz.sampling_frequency"), 9);
	zassert_equal(dronecan_param_count(dc), ARRAY_SIZE(names));
}

ZTEST(dronecan_param, test_a_known_sensor_gets_its_attributes_without_a_list)
{
	struct sensor_value def;
	const struct dronecan_param *p = dronecan_param_get(dc, 10, &def);

	zassert_str_equal(p->name, "imu_k.accel_xyz.sampling_frequency");
	zassert_true(p->listed);
	zassert_equal(p->sensor, imu2);
	zassert_equal(p->chan, SENSOR_CHAN_ACCEL_XYZ);
	zassert_equal(p->attr, SENSOR_ATTR_SAMPLING_FREQUENCY);
	zassert_equal(p->type, DRONECAN_PARAM_REAL);
	zassert_equal(def.val1, 100);

	p = dronecan_param_get(dc, 13, &def);
	zassert_str_equal(p->name, "imu_k.gyro_xyz.full_scale");
	zassert_equal(p->chan, SENSOR_CHAN_GYRO_XYZ);
	zassert_equal(p->attr, SENSOR_ATTR_FULL_SCALE);
	zassert_equal(def.val1, 35);
}

// imu_b is a sensor of the known kind too, but it lists its channels and not the gyroscope
ZTEST(dronecan_param, test_channels_listed_in_a_child_win_over_the_known_ones)
{
	zassert_equal(dronecan_param_find(dc, "imu_b.accel_xyz.full_scale"), 5);
	zassert_equal(dronecan_param_find(dc, "imu_b.gyro_xyz.full_scale"), -ENOENT);
	// A sensor has parameters only through a child, there are none with its label
	zassert_equal(dronecan_param_find(dc, "imu0.accel_xyz.sampling_frequency"), -ENOENT);
	zassert_equal(dronecan_param_find(dc, "imu2.accel_xyz.sampling_frequency"), -ENOENT);
}

ZTEST(dronecan_param, test_unsupported_attributes_are_left_out)
{
	// The imu gives no oversampling or offset, the baro gives nothing
	zassert_equal(dronecan_param_find(dc, "imu_b.accel_xyz.oversampling"), -ENOENT);
	zassert_equal(dronecan_param_find(dc, "imu_b.accel_xyz.offset"), -ENOENT);
	zassert_equal(dronecan_param_find(dc, "baro.press.offset"), -ENOENT);
}

ZTEST(dronecan_param, test_only_what_is_not_listed_is_probed)
{
	test_sensor_reset_probes(imu0);
	test_sensor_reset_probes(imu1);
	test_sensor_reset_probes(baro0);
	test_sensor_reset_probes(imu2);
	zassert_ok(dronecan_param_init(dc));

	// imu_a: 2 channels x the 2 attributes it lists, imu_c: 1, the repeated one is not probed
	zassert_equal(test_sensor_probes(imu0), 5);
	// imu_b: 1 channel x all 7 attributes
	zassert_equal(test_sensor_probes(imu1), 7);
	// baro: 1 channel x 1 listed attribute
	zassert_equal(test_sensor_probes(baro0), 1);
	// imu_k: the 4 attributes of the known driver
	zassert_equal(test_sensor_probes(imu2), 4);
}

ZTEST(dronecan_param, test_the_parameter_every_node_has)
{
	char buf[128];
	struct sensor_value v = {0};
	const struct dronecan_param *p = dronecan_param_get(dc, 14, NULL);
	int len;

	zassert_str_equal(p->name, "DRONECAN_STACK");
	zassert_equal(p->type, DRONECAN_PARAM_STRING);
	zassert_true(p->read_only);
	zassert_is_null(p->sensor);

	len = dronecan_param_read_string(dc, 14, buf, sizeof(buf));
	zassert_true(len > (int)strlen("zephyr-dronecan "), "%d", len);
	zassert_mem_equal(buf, "zephyr-dronecan ", strlen("zephyr-dronecan "));
	zassert_not_null(strstr(buf, ", Zephyr "), "%s", buf);
	zassert_equal(strlen(buf), len);

	// DRONECAN_STACK is a string and it is read only
	zassert_equal(dronecan_param_read_string(dc, 14, buf, 4), -ENOSPC);
	zassert_equal(dronecan_param_read_string(dc, 0, buf, sizeof(buf)), -EINVAL);
	zassert_equal(dronecan_param_read(dc, 14, &v), -ENOTSUP);
	zassert_equal(dronecan_param_write(dc, 14, &v), -EPERM);
	zassert_equal(dronecan_param_find(dc, "DRONECAN_STACK"), 14);
}

ZTEST(dronecan_param, test_find)
{
	for (uint16_t i = 0; i < ARRAY_SIZE(names); i++) {
		zassert_equal(dronecan_param_find(dc, names[i]), i, "%s", names[i]);
	}
	zassert_equal(dronecan_param_find(dc, "nope"), -ENOENT);
	zassert_equal(dronecan_param_find(dc, ""), -ENOENT);
	zassert_equal(dronecan_param_find(dc, NULL), -ENOENT);
}

ZTEST(dronecan_param, test_read)
{
	struct sensor_value v = {0};
	struct sensor_value set = {400, 0};

	// A sensor attribute comes from the driver, so it follows a change in the driver
	zassert_ok(dronecan_param_read(dc, 0, &v));
	zassert_equal(v.val1, 100);
	zassert_ok(sensor_attr_set(imu0, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY,
				   &set));
	zassert_ok(dronecan_param_read(dc, 0, &v));
	zassert_equal(v.val1, 400);

	// The default is the value found at init
	zassert_not_null(dronecan_param_get(dc, 0, &v));
	zassert_equal(v.val1, 100);

	// An extra parameter starts at its default
	zassert_ok(dronecan_param_read(dc, 7, &v));
	zassert_equal(v.val1, 1);
	zassert_equal(v.val2, 500000);

	// Restore the driver for the other tests
	set.val1 = 100;
	zassert_ok(sensor_attr_set(imu0, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY,
				   &set));
}

ZTEST(dronecan_param, test_init_again_gives_the_same_list)
{
	zassert_ok(dronecan_param_init(dc));
	zassert_ok(dronecan_param_init(dc));
	zassert_equal(dronecan_param_count(dc), ARRAY_SIZE(names));
	for (uint16_t i = 0; i < ARRAY_SIZE(names); i++) {
		zassert_str_equal(dronecan_param_get(dc, i, NULL)->name, names[i]);
	}
}

ZTEST(dronecan_param, test_the_application_reads_a_parameter_by_name)
{
	int32_t i;
	float f;
	bool b;

	zassert_ok(dronecan_get_param_int(dc, "TEST_INT", &i));
	zassert_equal(i, 5);
	zassert_ok(dronecan_get_param_real(dc, "TEST_REAL", &f));
	zassert_equal(f, 1.5f);
	zassert_ok(dronecan_get_param_bool(dc, "TEST_BOOL", &b));
	zassert_true(b);

	// What a client sets is what the application reads
	struct sensor_value set = {7, 0};

	zassert_ok(dronecan_param_write(dc, dronecan_param_find(dc, "TEST_INT"), &set));
	zassert_ok(dronecan_get_param_int(dc, "TEST_INT", &i));
	zassert_equal(i, 7);

	// A sensor attribute is read from its driver
	zassert_ok(dronecan_get_param_real(dc, "imu_a.accel_xyz.sampling_frequency", &f));
	zassert_equal(f, 100.0f);
}

ZTEST(dronecan_param, test_the_application_reads_with_the_wrong_name_or_type)
{
	int32_t i;
	float f;
	bool b;

	zassert_equal(dronecan_get_param_int(dc, "NO_SUCH_PARAM", &i), -ENOENT);
	zassert_equal(dronecan_get_param_int(dc, "TEST_REAL", &i), -EINVAL);
	zassert_equal(dronecan_get_param_real(dc, "TEST_BOOL", &f), -EINVAL);
	zassert_equal(dronecan_get_param_bool(dc, "TEST_INT", &b), -EINVAL);
	// A string cannot be read this way
	zassert_equal(dronecan_get_param_int(dc, "DRONECAN_STACK", &i), -EINVAL);
}

ZTEST(dronecan_param, test_bad_arguments)
{
	struct sensor_value v;

	zassert_is_null(dronecan_param_get(dc, ARRAY_SIZE(names), NULL));
	zassert_equal(dronecan_param_read(dc, ARRAY_SIZE(names), &v), -EINVAL);
	zassert_equal(dronecan_param_read(dc, 0, NULL), -EINVAL);

	// A device that is not a DroneCAN node has no parameters
	zassert_equal(dronecan_param_init(imu0), -EINVAL);
	zassert_equal(dronecan_param_count(imu0), 0);
	zassert_is_null(dronecan_param_get(imu0, 0, NULL));
	zassert_equal(dronecan_param_find(imu0, "TEST_INT"), -ENOENT);
	zassert_equal(dronecan_param_read(imu0, 0, &v), -EINVAL);
}
