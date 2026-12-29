/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// Saving the parameters, with the simulated flash of native_sim as the storage

#include <string.h>

#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/crc.h>
#include <zephyr/ztest.h>

#include "dronecan_param.h"

static const struct device *const dc = DEVICE_DT_GET(DT_NODELABEL(dronecan0));
static const struct device *const imu1 = DEVICE_DT_GET(DT_NODELABEL(imu1));

// A parameter that is the only one of its sensor attribute, imu_a and imu_c share one
#define ACCEL_HZ "imu_b.accel_xyz.sampling_frequency"

// What a saved value looks like, as dronecan_param.c writes it
struct stored {
	struct sensor_value value;
	char name[DRONECAN_PARAM_NAME_MAX + 1];
};

static int count_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		    void *param)
{
	(*(int *)param)++;
	return 0;
}

// How many values are saved
static int saved(void)
{
	char subtree[SETTINGS_FULL_NAME_LEN];
	int n = 0;

	snprintk(subtree, sizeof(subtree), "dronecan/%s", dc->name);
	zassert_ok(settings_load_subtree_direct(subtree, count_cb, &n));
	return n;
}

static void save_entry(const char *name, int32_t val1, int32_t val2)
{
	char key[SETTINGS_FULL_NAME_LEN];
	struct stored s = {.value = {val1, val2}};

	snprintk(key, sizeof(key), "dronecan/%s/%08x", dc->name,
		 crc32_ieee((const uint8_t *)name, strlen(name)));
	strncpy(s.name, name, sizeof(s.name));
	zassert_ok(settings_save_one(key, &s, sizeof(s)));
}

static void set(const char *name, int32_t val1, int32_t val2)
{
	struct sensor_value v = {val1, val2};
	int index = dronecan_param_find(dc, name);

	zassert_true(index >= 0, "%s", name);
	zassert_ok(dronecan_param_write(dc, index, &v));
}

static struct sensor_value get(const char *name)
{
	struct sensor_value v = {0};
	int index = dronecan_param_find(dc, name);

	zassert_true(index >= 0, "%s", name);
	zassert_ok(dronecan_param_read(dc, index, &v));
	return v;
}

// What a reset does: the sensor is as at power on, and the node probes and loads what is saved
static void power_cycle(void)
{
	const struct sensor_value hz = {100, 0};

	zassert_ok(sensor_attr_set(imu1, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY,
				   &hz));
	zassert_ok(dronecan_param_init(dc));
	zassert_ok(dronecan_param_load(dc));
}

static void before(void *fixture)
{
	// A simulated flash keeps what an earlier run saved, if it is not cleaned
	dronecan_param_erase(dc);
	power_cycle();
	zassert_equal(saved(), 0, "erasing does not leave anything saved");
}

static void after(void *fixture)
{
	// Nothing stays saved for the other suites, and the sensor goes back to its default
	dronecan_param_erase(dc);
	power_cycle();
}

ZTEST_SUITE(dronecan_storage, NULL, NULL, before, after, NULL);

ZTEST(dronecan_storage, test_what_is_saved_is_there_after_a_reset)
{
	set("TEST_INT", 7, 0);
	set("TEST_REAL", 2, 500000);
	set("TEST_BOOL", 0, 0);
	set(ACCEL_HZ, 400, 0);
	zassert_ok(dronecan_param_save(dc));
	zassert_equal(saved(), 4);

	power_cycle();
	zassert_equal(get("TEST_INT").val1, 7);
	zassert_equal(get("TEST_REAL").val1, 2);
	zassert_equal(get("TEST_REAL").val2, 500000);
	zassert_equal(get("TEST_BOOL").val1, 0);
	zassert_equal(get(ACCEL_HZ).val1, 400, "the driver has the saved value");

	// The default is what the sensor had before the saved value was applied
	struct sensor_value def;

	zassert_not_null(dronecan_param_get(dc, dronecan_param_find(dc, ACCEL_HZ), &def));
	zassert_equal(def.val1, 100);
}

ZTEST(dronecan_storage, test_only_what_differs_from_the_default_is_saved)
{
	zassert_ok(dronecan_param_save(dc));
	zassert_equal(saved(), 0, "the defaults are not saved");

	set("TEST_INT", 7, 0);
	zassert_ok(dronecan_param_save(dc));
	zassert_equal(saved(), 1);

	// Back to the default, so the saved value goes
	set("TEST_INT", 5, 0);
	zassert_ok(dronecan_param_save(dc));
	zassert_equal(saved(), 0);
}

ZTEST(dronecan_storage, test_the_stack_parameter_is_not_saved)
{
	zassert_ok(dronecan_param_save(dc));
	zassert_equal(saved(), 0);
}

ZTEST(dronecan_storage, test_erase_goes_back_to_the_defaults_and_deletes_what_was_saved)
{
	set("TEST_INT", 7, 0);
	set(ACCEL_HZ, 400, 0);
	zassert_ok(dronecan_param_save(dc));
	zassert_equal(saved(), 2);

	zassert_ok(dronecan_param_erase(dc));
	zassert_equal(saved(), 0);
	zassert_equal(get("TEST_INT").val1, 5, "the running node is at the default too");
	zassert_equal(get(ACCEL_HZ).val1, 100);

	power_cycle();
	zassert_equal(get("TEST_INT").val1, 5);
	zassert_equal(get(ACCEL_HZ).val1, 100);
}

ZTEST(dronecan_storage, test_a_saved_value_of_a_parameter_that_is_gone_is_ignored)
{
	save_entry("GONE", 1, 0);
	zassert_equal(saved(), 1);

	power_cycle();
	zassert_equal(get("TEST_INT").val1, 5);
	zassert_equal(dronecan_param_find(dc, "GONE"), -ENOENT);
}

ZTEST(dronecan_storage, test_a_saved_value_that_is_not_allowed_any_more_is_not_set)
{
	// The limits of TEST_INT are 0 to 10
	save_entry("TEST_INT", 99, 0);
	power_cycle();
	zassert_equal(get("TEST_INT").val1, 5);
}

ZTEST(dronecan_storage, test_an_entry_that_is_not_ours_is_ignored)
{
	char subtree[SETTINGS_FULL_NAME_LEN];
	const uint8_t junk[3] = {1, 2, 3};

	snprintk(subtree, sizeof(subtree), "dronecan/%s/junk", dc->name);
	zassert_ok(settings_save_one(subtree, junk, sizeof(junk)));

	power_cycle();
	zassert_equal(get("TEST_INT").val1, 5);
	zassert_ok(settings_delete(subtree));
}
