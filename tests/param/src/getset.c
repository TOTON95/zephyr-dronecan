/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// GetSet, as a client like GUI Tool sends it: libcanard on the same controller as the node

#include <string.h>

#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <canard.h>
#include <dronecan.h>
#include <uavcan.protocol.param.GetSet.h>

#include "dronecan_param.h"

#define CLIENT_ID 99
#define NODE_ID   42

static const struct device *const dc = DEVICE_DT_GET(DT_NODELABEL(dronecan0));
static const struct device *const can = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));
static const struct device *const imu0 = DEVICE_DT_GET(DT_NODELABEL(imu0));

static CanardInstance client;
static uint8_t client_arena[64 * CANARD_MEM_BLOCK_SIZE] __aligned(8);
CAN_MSGQ_DEFINE(client_msgq, 32);

static struct uavcan_protocol_param_GetSetResponse rsp;
static bool got;
static bool decode_failed;
static uint8_t client_tid;
static int filter_id;

static bool client_should_accept(const CanardInstance *ins, uint64_t *sig, uint16_t id,
				 CanardTransferType type, uint8_t source)
{
	if (type != CanardTransferTypeResponse || id != UAVCAN_PROTOCOL_PARAM_GETSET_ID) {
		return false;
	}
	*sig = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE;
	return true;
}

static void client_on_reception(CanardInstance *ins, CanardRxTransfer *t)
{
	decode_failed = uavcan_protocol_param_GetSetResponse_decode(t, &rsp);
	got = true;
}

static void send_request(const struct uavcan_protocol_param_GetSetRequest *req)
{
	uint8_t buf[UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE];
	struct uavcan_protocol_param_GetSetRequest copy = *req;
	const CanardCANFrame *cf;
	uint32_t len = uavcan_protocol_param_GetSetRequest_encode(&copy, buf);

	zassert_true(canardRequestOrRespond(&client, NODE_ID,
					    UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE,
					    UAVCAN_PROTOCOL_PARAM_GETSET_ID, &client_tid,
					    CANARD_TRANSFER_PRIORITY_MEDIUM, CanardRequest, buf,
					    len) > 0);
	while ((cf = canardPeekTxQueue(&client)) != NULL) {
		struct can_frame f = {
			.id = cf->id & CANARD_CAN_EXT_ID_MASK,
			.flags = CAN_FRAME_IDE,
			.dlc = can_bytes_to_dlc(cf->data_len),
		};

		memcpy(f.data, cf->data, cf->data_len);
		zassert_ok(can_send(can, &f, K_MSEC(100), NULL, NULL));
		canardPopTxQueue(&client);
	}
}

// Feed the client what arrives on the controller until the response shows up or the time is up
static bool wait_response(k_timeout_t timeout)
{
	k_timepoint_t end = sys_timepoint_calc(timeout);
	struct can_frame f;

	while (!got && k_msgq_get(&client_msgq, &f, sys_timepoint_timeout(end)) == 0) {
		CanardCANFrame cf = {
			.id = f.id | CANARD_CAN_FRAME_EFF,
			.data_len = can_dlc_to_bytes(f.dlc),
		};

		memcpy(cf.data, f.data, cf.data_len);
		canardHandleRxFrame(&client, &cf, k_ticks_to_us_floor64(k_uptime_ticks()) + 1U);
	}
	return got;
}

static void ask(const struct uavcan_protocol_param_GetSetRequest *req)
{
	memset(&rsp, 0, sizeof(rsp));
	got = false;
	decode_failed = false;
	send_request(req);
	zassert_true(wait_response(K_MSEC(500)), "no answer");
	zassert_false(decode_failed, "the answer does not decode");
}

static struct uavcan_protocol_param_GetSetRequest named(const char *name)
{
	struct uavcan_protocol_param_GetSetRequest req = {0};

	req.name.len = strlen(name);
	memcpy(req.name.data, name, req.name.len);
	return req;
}

static void get(const char *name)
{
	struct uavcan_protocol_param_GetSetRequest req = named(name);

	ask(&req);
}

static void set(const char *name, const struct uavcan_protocol_param_Value *value)
{
	struct uavcan_protocol_param_GetSetRequest req = named(name);

	req.value = *value;
	ask(&req);
}

static struct uavcan_protocol_param_Value integer(int64_t v)
{
	struct uavcan_protocol_param_Value value = {
		.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE,
		.integer_value = v,
	};

	return value;
}

static struct uavcan_protocol_param_Value real(float v)
{
	struct uavcan_protocol_param_Value value = {
		.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE,
		.real_value = v,
	};

	return value;
}

static struct uavcan_protocol_param_Value boolean(bool v)
{
	struct uavcan_protocol_param_Value value = {
		.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE,
		.boolean_value = v,
	};

	return value;
}

static void *setup(void)
{
	canardInit(&client, client_arena, sizeof(client_arena), client_on_reception,
		   client_should_accept, NULL);
	canardSetLocalNodeID(&client, CLIENT_ID);
	return NULL;
}

static void before(void *fixture)
{
	static const struct can_filter all = {.id = 0, .mask = 0, .flags = CAN_FILTER_IDE};

	zassert_ok(dronecan_start(dc));
	filter_id = can_add_rx_filter_msgq(can, &client_msgq, &all);
	zassert_true(filter_id >= 0);
	k_msgq_purge(&client_msgq);
}

static void after(void *fixture)
{
	// What a test set in the fake sensor goes back, and the extra parameters to their defaults
	const struct sensor_value accel_hz = {100, 0}, accel_fs = {157, 0};

	sensor_attr_set(imu0, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY, &accel_hz);
	sensor_attr_set(imu0, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_FULL_SCALE, &accel_fs);
	dronecan_param_init(dc);

	can_remove_rx_filter(can, filter_id);
	dronecan_stop(dc);
}

ZTEST_SUITE(dronecan_getset, NULL, setup, before, after, NULL);

ZTEST(dronecan_getset, test_get_a_sensor_attribute)
{
	get("imu_a.accel_xyz.sampling_frequency");

	zassert_equal(rsp.name.len, strlen("imu_a.accel_xyz.sampling_frequency"));
	zassert_mem_equal(rsp.name.data, "imu_a.accel_xyz.sampling_frequency", rsp.name.len);
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE);
	zassert_equal(rsp.value.real_value, 100.0f);
	zassert_equal(rsp.default_value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE);
	zassert_equal(rsp.default_value.real_value, 100.0f);
	// The driver gives no limits
	zassert_equal(rsp.min_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY);
	zassert_equal(rsp.max_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY);
}

ZTEST(dronecan_getset, test_get_an_extra_parameter_with_limits)
{
	get("TEST_INT");

	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE);
	zassert_equal(rsp.value.integer_value, 5);
	zassert_equal(rsp.default_value.integer_value, 5);
	zassert_equal(rsp.min_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE);
	zassert_equal(rsp.min_value.integer_value, 0);
	zassert_equal(rsp.max_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE);
	zassert_equal(rsp.max_value.integer_value, 10);
}

ZTEST(dronecan_getset, test_get_a_real_and_a_boolean_parameter)
{
	get("TEST_REAL");
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE);
	zassert_equal(rsp.value.real_value, 1.5f);
	zassert_equal(rsp.min_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY);

	get("TEST_BOOL");
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE);
	zassert_equal(rsp.value.boolean_value, 1);
	zassert_equal(rsp.max_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY);
}

ZTEST(dronecan_getset, test_get_the_stack_parameter)
{
	get("DRONECAN_STACK");

	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE);
	zassert_true(rsp.value.string_value.len > strlen("zephyr-dronecan "));
	zassert_mem_equal(rsp.value.string_value.data, "zephyr-dronecan ",
			  strlen("zephyr-dronecan "));
	// It is its own default, and there are no limits
	zassert_equal(rsp.default_value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE);
	zassert_equal(rsp.default_value.string_value.len, rsp.value.string_value.len);
	zassert_mem_equal(rsp.default_value.string_value.data, rsp.value.string_value.data,
			  rsp.value.string_value.len);
	zassert_equal(rsp.min_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY);
	zassert_equal(rsp.max_value.union_tag, UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY);
}

ZTEST(dronecan_getset, test_the_stack_parameter_can_not_be_set)
{
	struct uavcan_protocol_param_Value value = {
		.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE,
		.string_value = {.len = 3, .data = "abc"},
	};

	set("DRONECAN_STACK", &value);
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE);
	zassert_mem_equal(rsp.value.string_value.data, "zephyr-dronecan ",
			  strlen("zephyr-dronecan "), "the answer shows it was not set");
}

// How a client lists the parameters: by index until the answer is empty
ZTEST(dronecan_getset, test_the_list_by_index)
{
	uint16_t count = dronecan_param_count(dc);

	for (uint16_t i = 0; i < count; i++) {
		struct uavcan_protocol_param_GetSetRequest req = {.index = i};
		const struct dronecan_param *p = dronecan_param_get(dc, i, NULL);

		ask(&req);
		zassert_equal(rsp.name.len, strlen(p->name), "index %u", i);
		zassert_mem_equal(rsp.name.data, p->name, rsp.name.len);
		zassert_not_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY);
	}

	for (uint16_t i = count; i < count + 2; i++) {
		struct uavcan_protocol_param_GetSetRequest req = {.index = i};

		ask(&req);
		zassert_equal(rsp.name.len, 0, "index %u", i);
		zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY);
	}
}

ZTEST(dronecan_getset, test_the_name_wins_over_the_index)
{
	struct uavcan_protocol_param_GetSetRequest req = named("TEST_INT");

	req.index = 0;
	ask(&req);
	zassert_equal(rsp.name.len, strlen("TEST_INT"));
	zassert_mem_equal(rsp.name.data, "TEST_INT", rsp.name.len);
}

ZTEST(dronecan_getset, test_an_unknown_parameter_gets_an_empty_answer)
{
	get("NOPE");
	zassert_equal(rsp.name.len, 0);
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY);

	// The longest name there can be, in several frames
	char name[DRONECAN_PARAM_NAME_MAX + 1];

	memset(name, 'x', DRONECAN_PARAM_NAME_MAX);
	name[DRONECAN_PARAM_NAME_MAX] = '\0';
	get(name);
	zassert_equal(rsp.name.len, 0);
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY);
}

ZTEST(dronecan_getset, test_set_a_sensor_attribute)
{
	struct sensor_value v;
	struct uavcan_protocol_param_Value value = real(400.0f);

	set("imu_a.accel_xyz.sampling_frequency", &value);
	zassert_equal(rsp.value.real_value, 400.0f, "the answer shows the new value");
	zassert_equal(rsp.default_value.real_value, 100.0f, "the default does not change");

	zassert_ok(sensor_attr_get(imu0, SENSOR_CHAN_ACCEL_XYZ, SENSOR_ATTR_SAMPLING_FREQUENCY,
				   &v));
	zassert_equal(v.val1, 400, "the driver has it");
}

ZTEST(dronecan_getset, test_set_an_extra_parameter_within_its_limits)
{
	struct uavcan_protocol_param_Value value = integer(7);

	set("TEST_INT", &value);
	zassert_equal(rsp.value.integer_value, 7);
	get("TEST_INT");
	zassert_equal(rsp.value.integer_value, 7, "it stays");
	zassert_equal(rsp.default_value.integer_value, 5);

	value = integer(10);
	set("TEST_INT", &value);
	zassert_equal(rsp.value.integer_value, 10, "the limits are inside");
	value = integer(0);
	set("TEST_INT", &value);
	zassert_equal(rsp.value.integer_value, 0);
}

ZTEST(dronecan_getset, test_a_value_outside_the_limits_is_not_set)
{
	struct uavcan_protocol_param_Value value = integer(11);

	set("TEST_INT", &value);
	zassert_equal(rsp.value.integer_value, 5, "the answer shows it was not set");
	value = integer(-1);
	set("TEST_INT", &value);
	zassert_equal(rsp.value.integer_value, 5);
}

ZTEST(dronecan_getset, test_a_value_of_another_type_is_not_set)
{
	struct uavcan_protocol_param_Value value = real(3.0f);

	set("TEST_INT", &value);
	zassert_equal(rsp.value.integer_value, 5);

	value = integer(0);
	set("TEST_BOOL", &value);
	zassert_equal(rsp.value.boolean_value, 1);

	value = boolean(false);
	set("TEST_REAL", &value);
	zassert_equal(rsp.value.real_value, 1.5f);
}

ZTEST(dronecan_getset, test_an_integer_is_taken_for_a_real_parameter)
{
	struct uavcan_protocol_param_Value value = integer(3);

	set("TEST_REAL", &value);
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE);
	zassert_equal(rsp.value.real_value, 3.0f);
}

ZTEST(dronecan_getset, test_set_a_boolean_parameter)
{
	struct uavcan_protocol_param_Value value = boolean(false);

	set("TEST_BOOL", &value);
	zassert_equal(rsp.value.boolean_value, 0);
	value = boolean(true);
	set("TEST_BOOL", &value);
	zassert_equal(rsp.value.boolean_value, 1);
}

ZTEST(dronecan_getset, test_set_an_unknown_parameter_changes_nothing)
{
	struct uavcan_protocol_param_Value value = integer(1);

	set("NOPE", &value);
	zassert_equal(rsp.name.len, 0);
	zassert_equal(rsp.value.union_tag, UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY);
	get("TEST_INT");
	zassert_equal(rsp.value.integer_value, 5);
}
