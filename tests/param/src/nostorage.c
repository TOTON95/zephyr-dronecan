/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// Settings without a backend: nothing can be saved, and the node must say so

#include <zephyr/ztest.h>

#include "dronecan_param.h"

static const struct device *const dc = DEVICE_DT_GET(DT_NODELABEL(dronecan0));

ZTEST_SUITE(dronecan_nostorage, NULL, NULL, NULL, NULL, NULL);

ZTEST(dronecan_nostorage, test_the_node_starts_and_nothing_is_saved)
{
	zassert_ok(dronecan_param_init(dc));
	zassert_equal(dronecan_param_load(dc), -ENODEV);
	zassert_equal(dronecan_param_save(dc), -ENODEV);
	zassert_equal(dronecan_param_erase(dc), -ENODEV);
}
