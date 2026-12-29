/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// ExecuteOpcode, as a client like GUI Tool sends it: libcanard on the same controller as the node

#include <string.h>

#include <zephyr/drivers/can.h>
#include <zephyr/kernel.h>
#include <zephyr/settings/settings.h>
#include <zephyr/ztest.h>

#include <canard.h>
#include <dronecan.h>
#include <uavcan.protocol.param.ExecuteOpcode.h>

#include "dronecan_param.h"

#define CLIENT_ID 99
#define NODE_ID   42

static const struct device *const dc = DEVICE_DT_GET(DT_NODELABEL(dronecan0));
static const struct device *const can = DEVICE_DT_GET(DT_CHOSEN(zephyr_canbus));

static CanardInstance client;
static uint8_t client_arena[64 * CANARD_MEM_BLOCK_SIZE] __aligned(8);
CAN_MSGQ_DEFINE(execute_msgq, 32);

static struct uavcan_protocol_param_ExecuteOpcodeResponse rsp;
static bool got;
static uint8_t client_tid;
static int filter_id;

static bool client_should_accept(const CanardInstance *ins, uint64_t *sig, uint16_t id,
				 CanardTransferType type, uint8_t source)
{
	if (type != CanardTransferTypeResponse || id != UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID) {
		return false;
	}
	*sig = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_SIGNATURE;
	return true;
}

static void client_on_reception(CanardInstance *ins, CanardRxTransfer *t)
{
	zassert_false(uavcan_protocol_param_ExecuteOpcodeResponse_decode(t, &rsp));
	got = true;
}

static void send_request(uint8_t opcode, int64_t argument)
{
	struct uavcan_protocol_param_ExecuteOpcodeRequest req = {.opcode = opcode,
								 .argument = argument};
	uint8_t buf[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE];
	const CanardCANFrame *cf;
	uint32_t len = uavcan_protocol_param_ExecuteOpcodeRequest_encode(&req, buf);

	zassert_true(canardRequestOrRespond(&client, NODE_ID,
					    UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_SIGNATURE,
					    UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID, &client_tid,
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

	while (!got && k_msgq_get(&execute_msgq, &f, sys_timepoint_timeout(end)) == 0) {
		CanardCANFrame cf = {
			.id = f.id | CANARD_CAN_FRAME_EFF,
			.data_len = can_dlc_to_bytes(f.dlc),
		};

		memcpy(cf.data, f.data, cf.data_len);
		canardHandleRxFrame(&client, &cf, k_ticks_to_us_floor64(k_uptime_ticks()) + 1U);
	}
	return got;
}

static void ask(uint8_t opcode, int64_t argument)
{
	memset(&rsp, 0, sizeof(rsp));
	got = false;
	send_request(opcode, argument);
	zassert_true(wait_response(K_MSEC(1000)), "no answer");
}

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

static void set_test_int(int32_t v)
{
	struct sensor_value val = {v, 0};

	zassert_ok(dronecan_param_write(dc, dronecan_param_find(dc, "TEST_INT"), &val));
}

static int32_t test_int(void)
{
	struct sensor_value val;

	zassert_ok(dronecan_param_read(dc, dronecan_param_find(dc, "TEST_INT"), &val));
	return val.val1;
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
	dronecan_param_erase(dc);
	filter_id = can_add_rx_filter_msgq(can, &execute_msgq, &all);
	zassert_true(filter_id >= 0);
	k_msgq_purge(&execute_msgq);
}

static int refuse_count;
static enum dronecan_param_opcode refused_op;

static int refuse(const struct device *dev, enum dronecan_param_opcode op, void *user_data)
{
	zassert_equal(user_data, &refuse_count);
	refuse_count++;
	refused_op = op;
	return -EBUSY;
}

static void after(void *fixture)
{
	dronecan_set_param_handler(dc, NULL, NULL);
	dronecan_param_erase(dc);
	can_remove_rx_filter(can, filter_id);
	dronecan_stop(dc);
}

ZTEST_SUITE(dronecan_execute, NULL, setup, before, after, NULL);

ZTEST(dronecan_execute, test_save)
{
	set_test_int(7);
	ask(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 1234);

	zassert_true(rsp.ok);
	zassert_equal(rsp.argument, 1234, "the argument comes back");
	zassert_equal(saved(), 1);
}

ZTEST(dronecan_execute, test_erase)
{
	set_test_int(7);
	ask(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 0);
	zassert_equal(saved(), 1);

	ask(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE, 0);
	zassert_true(rsp.ok);
	zassert_equal(saved(), 0);
	zassert_equal(test_int(), 5, "the running node is at the default too");
}

ZTEST(dronecan_execute, test_the_application_refuses_a_save)
{
	refuse_count = 0;
	dronecan_set_param_handler(dc, refuse, &refuse_count);
	set_test_int(7);
	ask(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 0);

	zassert_false(rsp.ok);
	zassert_equal(refuse_count, 1);
	zassert_equal(refused_op, DRONECAN_PARAM_SAVE);
	zassert_equal(saved(), 0, "nothing was saved");
}

ZTEST(dronecan_execute, test_the_application_refuses_an_erase)
{
	set_test_int(7);
	ask(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 0);
	zassert_equal(saved(), 1);

	refuse_count = 0;
	dronecan_set_param_handler(dc, refuse, &refuse_count);
	ask(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE, 0);

	zassert_false(rsp.ok);
	zassert_equal(refused_op, DRONECAN_PARAM_ERASE);
	zassert_equal(saved(), 1, "what was saved is still there");
	zassert_equal(test_int(), 7, "and so is the value");
}

ZTEST(dronecan_execute, test_without_a_handler_the_node_accepts)
{
	refuse_count = 0;
	dronecan_set_param_handler(dc, refuse, &refuse_count);
	dronecan_set_param_handler(dc, NULL, NULL);
	set_test_int(7);
	ask(UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE, 0);

	zassert_true(rsp.ok);
	zassert_equal(refuse_count, 0);
}

ZTEST(dronecan_execute, test_an_opcode_that_does_not_exist)
{
	set_test_int(7);
	ask(2, 0);

	zassert_false(rsp.ok);
	zassert_equal(saved(), 0);
}
