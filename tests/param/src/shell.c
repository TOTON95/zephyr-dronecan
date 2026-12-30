/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// dc param: the commands run on the dummy shell backend and print what it collects

#include <string.h>

#include <zephyr/shell/shell.h>
#include <zephyr/shell/shell_dummy.h>
#include <zephyr/ztest.h>

#include <dronecan.h>

#include "dronecan_param.h"

static const struct device *const dc = DEVICE_DT_GET(DT_NODELABEL(dronecan0));
static const struct device *const imu0 = DEVICE_DT_GET(DT_NODELABEL(imu0));
static const struct shell *sh;

// Runs a command and leaves its output in `out`
static int run(const char *cmd, const char **out)
{
	size_t size;
	int ret;

	shell_backend_dummy_clear_output(sh);
	ret = shell_execute_cmd(sh, cmd);
	*out = shell_backend_dummy_get_output(sh, &size);
	return ret;
}

static void *setup(void)
{
	sh = shell_backend_dummy_get_ptr();
	zassert_not_null(sh);
	WAIT_FOR(shell_ready(sh), 20000, k_msleep(1));
	zassert_true(shell_ready(sh), "the dummy shell is not ready");
	return NULL;
}

static void before(void *fixture)
{
	zassert_ok(dronecan_start(dc));
}

static void after(void *fixture)
{
	// Nothing stays saved, the extra parameters go back to their defaults and the fake sensor too
	const struct sensor_value accel_hz = {100, 0};

	dronecan_param_erase(dc);
	sensor_attr_set(imu0, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY, &accel_hz);
	dronecan_param_init(dc);
	dronecan_stop(dc);
}

ZTEST_SUITE(dronecan_shell_param, NULL, setup, before, after, NULL);

ZTEST(dronecan_shell_param, test_list_shows_every_parameter_with_its_value)
{
	const char *out;

	zassert_ok(run("dc param list dronecan0", &out));
	zassert_not_null(strstr(out, "imu_a.accel_xyz.sampling_frequency = 100"), "%s", out);
	zassert_not_null(strstr(out, "TEST_INT = 5"), "%s", out);
	zassert_not_null(strstr(out, "TEST_REAL = 1.5"), "%s", out);
	zassert_not_null(strstr(out, "TEST_BOOL = true"), "%s", out);
	zassert_not_null(strstr(out, "DRONECAN_STACK = "), "%s", out);
}

ZTEST(dronecan_shell_param, test_get_prints_one_parameter)
{
	const char *out;

	zassert_ok(run("dc param get dronecan0 TEST_REAL", &out));
	zassert_not_null(strstr(out, "TEST_REAL = 1.5"), "%s", out);
}

ZTEST(dronecan_shell_param, test_set_an_integer_a_real_and_a_boolean)
{
	const char *out;
	int32_t i;
	float r;
	bool b;

	zassert_ok(run("dc param set dronecan0 TEST_INT 7", &out));
	zassert_not_null(strstr(out, "TEST_INT = 7"), "%s", out);
	zassert_ok(dronecan_get_param_int(dc, "TEST_INT", &i));
	zassert_equal(i, 7);

	zassert_ok(run("dc param set dronecan0 TEST_REAL -0.25", &out));
	zassert_not_null(strstr(out, "TEST_REAL = -0.25"), "%s", out);
	zassert_ok(dronecan_get_param_real(dc, "TEST_REAL", &r));
	zassert_within(r, -0.25f, 1e-6f);

	// An integer is fine for a real parameter
	zassert_ok(run("dc param set dronecan0 TEST_REAL 3", &out));
	zassert_not_null(strstr(out, "TEST_REAL = 3.0"), "%s", out);

	zassert_ok(run("dc param set dronecan0 TEST_BOOL false", &out));
	zassert_ok(dronecan_get_param_bool(dc, "TEST_BOOL", &b));
	zassert_false(b);
}

ZTEST(dronecan_shell_param, test_set_a_sensor_attribute)
{
	const char *out;

	zassert_ok(run("dc param set dronecan0 imu_a.accel_xyz.sampling_frequency 200", &out));
	zassert_not_null(strstr(out, "imu_a.accel_xyz.sampling_frequency = 200"), "%s", out);
}

ZTEST(dronecan_shell_param, test_a_value_out_of_its_limits_is_refused)
{
	const char *out;
	int32_t i;

	zassert_equal(run("dc param set dronecan0 TEST_INT 11", &out), -ERANGE);
	zassert_ok(dronecan_get_param_int(dc, "TEST_INT", &i));
	zassert_equal(i, 5);
}

ZTEST(dronecan_shell_param, test_what_is_not_valid_is_refused)
{
	const char *out;

	zassert_equal(run("dc param set dronecan0 TEST_INT abc", &out), -EINVAL);
	zassert_equal(run("dc param set dronecan0 TEST_INT 1.5", &out), -EINVAL);
	zassert_equal(run("dc param set dronecan0 TEST_REAL 1.2.3", &out), -EINVAL);
	zassert_equal(run("dc param set dronecan0 TEST_BOOL maybe", &out), -EINVAL);
	zassert_equal(run("dc param set dronecan0 DRONECAN_STACK x", &out), -EPERM);
	zassert_equal(run("dc param get dronecan0 NO_SUCH", &out), -ENOENT);
	zassert_equal(run("dc param get nodev TEST_INT", &out), -ENODEV);
}

#ifdef CONFIG_SETTINGS_NONE
ZTEST(dronecan_shell_param, test_without_storage_save_and_erase_say_so)
{
	const char *out;

	zassert_equal(run("dc param save dronecan0", &out), -ENODEV);
	zassert_not_null(strstr(out, "no storage"), "%s", out);
	zassert_equal(run("dc param erase dronecan0", &out), -ENODEV);
}
#else
ZTEST(dronecan_shell_param, test_save_keeps_a_value_and_erase_goes_back_to_the_default)
{
	const char *out;
	int32_t i;

	zassert_ok(run("dc param set dronecan0 TEST_INT 7", &out));
	zassert_ok(run("dc param save dronecan0", &out));
	zassert_not_null(strstr(out, "parameters saved"), "%s", out);

	// What a reset does
	zassert_ok(dronecan_param_init(dc));
	zassert_ok(dronecan_param_load(dc));
	zassert_ok(dronecan_get_param_int(dc, "TEST_INT", &i));
	zassert_equal(i, 7);

	zassert_ok(run("dc param erase dronecan0", &out));
	zassert_not_null(strstr(out, "parameters erased"), "%s", out);
	zassert_ok(dronecan_get_param_int(dc, "TEST_INT", &i));
	zassert_equal(i, 5);

	zassert_ok(dronecan_param_init(dc));
	zassert_ok(dronecan_param_load(dc));
	zassert_ok(dronecan_get_param_int(dc, "TEST_INT", &i));
	zassert_equal(i, 5, "nothing is left to load");
}
#endif
