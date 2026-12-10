/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT zephyr_dronecan

#include <dronecan.h>

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/drivers/hwinfo.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/atomic.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/reboot.h>
#include <zephyr/sys/slist.h>

#include <canard.h>
#include <uavcan.protocol.GetNodeInfo.h>
#include <uavcan.protocol.NodeStatus.h>
#include <uavcan.protocol.RestartNode.h>
#include <uavcan.protocol.dynamic_node_id.Allocation.h>

#ifdef CONFIG_DRONECAN_SERVICE_PARAM
#include "dronecan_param.h"
#endif

LOG_MODULE_REGISTER(dronecan, CONFIG_DRONECAN_LOG_LEVEL);

#define DRONECAN_MAX_NODES 128 // node IDs 0..127

struct dronecan_config {
	const struct device *can_bus[1]; // one bus for now; index = interface id
	uint8_t num_ifaces;
	uint8_t node_id;
	uint8_t *arena;
	size_t arena_size;
	struct k_msgq *rx_msgq;
	k_thread_stack_t *rx_stack;
	size_t rx_stack_size;
	k_thread_stack_t *tx_stack;
	size_t tx_stack_size;
	k_thread_stack_t *hk_stack;
	size_t hk_stack_size;
};

struct dronecan_pub {
	uint16_t id;
	uint8_t transfer_id;
};

#define NODE_UID_LEN 16
#if defined(CONFIG_DRONECAN_DNIA_SERVER) || defined(CONFIG_DRONECAN_DNIA_CLIENT)
#define DNIA_UID_LEN NODE_UID_LEN
#endif

#ifdef CONFIG_DRONECAN_DNIA_SERVER
#define DNIA_ID_MIN 10
#define DNIA_ID_MAX 125

struct dnia_grant {
	uint8_t uid[DNIA_UID_LEN];
	uint8_t id;
};

struct dnia {
	enum { DNIA_IDLE, DNIA_WAIT_2, DNIA_WAIT_3 } state;
	uint8_t uid[DNIA_UID_LEN];
	uint8_t uid_len;
	int64_t deadline_ms;
	uint8_t tid;
	struct dnia_grant grants[CONFIG_DRONECAN_DNIA_MAX_GRANTS];
	uint8_t num_grants;
	uint8_t next_grant;
};
#endif

#ifdef CONFIG_DRONECAN_DNIA_CLIENT
struct dnia_client {
	atomic_t busy;
	bool active; // canard_mtx: a request is waiting for answers
	uint8_t uid[DNIA_UID_LEN];
	uint8_t echoed; // unique ID bytes the allocator has repeated back
	uint8_t granted;
	struct k_sem answer;
};
#endif

// Lock order: lifecycle_mtx -> canard_mtx -> table_mtx, canard_mtx -> sub_mtx.
struct dronecan_data {
	const struct device *dev;
	CanardInstance canard;
	struct k_mutex lifecycle_mtx;
	struct k_mutex canard_mtx;
	struct k_mutex table_mtx;
	struct k_mutex sub_mtx;
	struct k_condvar sub_cv;
	sys_slist_t subs;
	sys_slist_t services; // guarded by sub_mtx
	const void *in_flight; // subscription or service running, guarded by sub_mtx

	struct k_thread rx_thread;
	struct k_work_q tx_workq; // one sender, so frames leave in queue order
	struct k_work tx_work;
	struct k_sem tx_done;
	int tx_status;
	bool tx_stuck; // only used by the TX work
	struct k_thread hk_thread;

	atomic_t started;
	int rx_filter_id;
	bool owns_controller; // we called can_start(), so we may call can_stop()

	uint8_t health;
	uint8_t mode;
	uint16_t vendor_status;

	struct dronecan_pub pub[CONFIG_DRONECAN_MAX_PUBLISHED_TYPES];
	uint8_t num_pub;

	// Written and read by the RX thread only
	struct dronecan_transfer rx_info;
	uint8_t rx_payload[CONFIG_DRONECAN_MAX_RX_PAYLOAD];
	bool rx_request; // the queued transfer is a service request
	bool rx_ready;
	uint8_t svc_response[CONFIG_DRONECAN_MAX_SERVICE_RESPONSE];
#ifdef CONFIG_DRONECAN_DNIA_SERVER
	struct dnia dnia; // canard_mtx
#endif
#ifdef CONFIG_DRONECAN_DNIA_CLIENT
	struct dnia_client dnia_cl;
#endif
#ifdef CONFIG_DRONECAN_SERVICE_GET_NODE_INFO
	struct dronecan_service node_info;
#endif
#ifdef CONFIG_DRONECAN_SERVICE_RESTART_NODE
	struct dronecan_service restart;
	struct k_work_delayable restart_work;
	dronecan_restart_cb_t restart_cb; // canard_mtx
	void *restart_user_data; // canard_mtx
#endif

	struct dronecan_stats stats;
#ifdef CONFIG_DRONECAN_NODE_TABLE
	struct dronecan_node_entry node_table[DRONECAN_MAX_NODES];
#endif
};

// libcanard callbacks

// libcanard treats a timestamp of 0 as an uninitialised receive state, so never return 0.
static uint64_t canard_time_usec(void)
{
	return k_ticks_to_us_floor64(k_uptime_ticks()) + 1U;
}

#if defined(CONFIG_DRONECAN_DNIA_CLIENT) || defined(CONFIG_DRONECAN_SERVICE_GET_NODE_INFO)
// Unique ID for a node, the MCU serial number is padded with zeros.
static int node_unique_id(uint8_t uid[NODE_UID_LEN])
{
	ssize_t n;
	memset(uid, 0, NODE_UID_LEN);
	n = hwinfo_get_device_id(uid, NODE_UID_LEN);
	if (n <= 0) {
		return n < 0 ? (int)n : -ENOTSUP;
	}
	return 0;
}
#endif //CONFIG_DRONECAN_DNIA_CLIENT

// Signature of a message somebody subscribed to, or of a service that has a handler.
static bool find_signature(struct dronecan_data *data, uint16_t id, bool request,
			   uint64_t *signature)
{
	bool found = false;

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	if (request) {
		struct dronecan_service *svc;

		SYS_SLIST_FOR_EACH_CONTAINER(&data->services, svc, node) {
			if (svc->data_type_id == id) {
				*signature = svc->signature;
				found = true;
				break;
			}
		}
	} else {
		struct dronecan_subscription *sub;

		SYS_SLIST_FOR_EACH_CONTAINER(&data->subs, sub, node) {
			if (sub->data_type_id == id) {
				*signature = sub->signature;
				found = true;
				break;
			}
		}
	}
	k_mutex_unlock(&data->sub_mtx);
	return found;
}

#ifdef CONFIG_DRONECAN_NODE_TABLE
static void node_status_update(struct dronecan_data *data, const CanardRxTransfer *t)
{
	struct uavcan_protocol_NodeStatus ns;
	struct dronecan_node_entry *e;

	if (t->source_node_id >= DRONECAN_MAX_NODES || uavcan_protocol_NodeStatus_decode(t, &ns)) {
		return;
	}

	k_mutex_lock(&data->table_mtx, K_FOREVER);
	e = &data->node_table[t->source_node_id];
	e->active = true;
	e->last_seen_ms = k_uptime_get_32();
	e->uptime_sec = ns.uptime_sec;
	e->health = ns.health;
	e->mode = ns.mode;
	e->vendor_status = ns.vendor_specific_status_code;
	k_mutex_unlock(&data->table_mtx);

	data->stats.rx_ns++;
}

static void expire_nodes(struct dronecan_data *data)
{
	uint32_t now = k_uptime_get_32();

	k_mutex_lock(&data->table_mtx, K_FOREVER);
	for (int i = 1; i < DRONECAN_MAX_NODES; i++) {
		struct dronecan_node_entry *e = &data->node_table[i];

		if (e->active && now - e->last_seen_ms > CONFIG_DRONECAN_NODE_TIMEOUT_MS) {
			e->active = false;
		}
	}
	k_mutex_unlock(&data->table_mtx);
}
#endif

#ifdef CONFIG_DRONECAN_DNIA_SERVER
// Returns the node ID granted to this unique ID, or grants a new one if it has none.
static uint8_t dnia_grant_id(struct dronecan_data *data, const uint8_t *uid)
{
	struct dnia *d = &data->dnia;
	uint8_t own = canardGetLocalNodeID(&data->canard);

	for (int i = 0; i < d->num_grants; i++) {
		if (memcmp(d->grants[i].uid, uid, DNIA_UID_LEN) == 0) {
			return d->grants[i].id;
		}
	}

	for (uint8_t id = DNIA_ID_MIN; id <= DNIA_ID_MAX; id++) {
		bool used = id == own;

		for (int i = 0; i < d->num_grants && !used; i++) {
			used = d->grants[i].id == id;
		}
		if (!used) {
			k_mutex_lock(&data->table_mtx, K_FOREVER);
			used = data->node_table[id].active;
			k_mutex_unlock(&data->table_mtx);
		}
		if (!used) {
			struct dnia_grant *g = &d->grants[d->next_grant];

			memcpy(g->uid, uid, DNIA_UID_LEN);
			g->id = id;
			d->next_grant = (d->next_grant + 1) % ARRAY_SIZE(d->grants);
			if (d->num_grants < ARRAY_SIZE(d->grants)) {
				d->num_grants++;
			}
			return id;
		}
	}
	return 0;
}

static void dnia_handle(struct dronecan_data *data, CanardRxTransfer *t)
{
	struct uavcan_protocol_dynamic_node_id_Allocation req;
	struct uavcan_protocol_dynamic_node_id_Allocation rsp = {0};
	uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];
	struct dnia *d = &data->dnia;
	int64_t now = k_uptime_get();
	bool last = false;

	// Only anonymous nodes ask, and an anonymous node cannot answer
	if (t->source_node_id != DRONECAN_NODE_ID_ANON ||
	    canardGetLocalNodeID(&data->canard) == DRONECAN_NODE_ID_ANON ||
	    uavcan_protocol_dynamic_node_id_Allocation_decode(t, &req)) {
		return;
	}
	canardReleaseRxTransferPayload(&data->canard, t); // we send from this callback
	data->stats.alloc_rx++;

	if (d->state != DNIA_IDLE && now > d->deadline_ms) {
		d->state = DNIA_IDLE;
	}

	if (req.first_part_of_unique_id) {
		d->uid_len = 0;
		d->state = DNIA_WAIT_2;
		data->stats.alloc_s1++;
	} else if (d->state == DNIA_WAIT_2) {
		d->state = DNIA_WAIT_3;
		data->stats.alloc_s2++;
	} else if (d->state == DNIA_WAIT_3) {
		d->state = DNIA_IDLE;
		data->stats.alloc_s3++;
		last = true;
	} else {
		return;
	}

	if (d->uid_len + req.unique_id.len > DNIA_UID_LEN) {
		d->state = DNIA_IDLE;
		return;
	}
	memcpy(d->uid + d->uid_len, req.unique_id.data, req.unique_id.len);
	d->uid_len += req.unique_id.len;
	d->deadline_ms = now + CONFIG_DRONECAN_DNIA_TIMEOUT_MS;

	rsp.unique_id.len = d->uid_len;
	memcpy(rsp.unique_id.data, d->uid, d->uid_len);

	if (last) {
		if (d->uid_len != DNIA_UID_LEN) {
			return;
		}
		rsp.node_id = dnia_grant_id(data, d->uid);
		if (rsp.node_id == 0) {
			return; // no free ID
		}
		data->stats.alloc_grant++;
		data->stats.last_grant_id = rsp.node_id;
	}

	canardBroadcast(&data->canard, UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE,
			UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID, &d->tid,
			CANARD_TRANSFER_PRIORITY_MEDIUM, buf,
			uavcan_protocol_dynamic_node_id_Allocation_encode(&rsp, buf));
}
#endif

#ifdef CONFIG_DRONECAN_DNIA_CLIENT
// Answers to our request come from the allocator. Call with canard_mtx held.
static void dnia_client_handle(struct dronecan_data *data, const CanardRxTransfer *t)
{
	struct uavcan_protocol_dynamic_node_id_Allocation rsp;
	struct dnia_client *c = &data->dnia_cl;

	if (!c->active || t->source_node_id == DRONECAN_NODE_ID_ANON ||
	    uavcan_protocol_dynamic_node_id_Allocation_decode(t, &rsp) ||
	    rsp.unique_id.len > DNIA_UID_LEN ||
	    memcmp(rsp.unique_id.data, c->uid, rsp.unique_id.len) != 0) {
		return; // not for us
	}

	if (rsp.node_id != 0) {
		if (rsp.unique_id.len != DNIA_UID_LEN) {
			return;
		}
		c->granted = rsp.node_id;
	} else {
		c->echoed = rsp.unique_id.len;
	}
	k_sem_give(&c->answer);
}
#endif

static bool dronecan_should_accept(const CanardInstance *ins, uint64_t *out_signature,
				   uint16_t data_type_id, CanardTransferType transfer_type,
				   uint8_t source_node_id)
{
	struct dronecan_data *data = ins->user_reference;

	if (transfer_type == CanardTransferTypeRequest) {
		return source_node_id != DRONECAN_NODE_ID_ANON &&
		       find_signature(data, data_type_id, true, out_signature);
	}
	if (transfer_type != CanardTransferTypeBroadcast) {
		return false;
	}

#if defined(CONFIG_DRONECAN_DNIA_SERVER) || defined(CONFIG_DRONECAN_DNIA_CLIENT)
	if (data_type_id == UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID) {
		*out_signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE;
		return true;
	}
#endif
	if (source_node_id == DRONECAN_NODE_ID_ANON) {
		return false;
	}
#ifdef CONFIG_DRONECAN_NODE_TABLE
	if (data_type_id == UAVCAN_PROTOCOL_NODESTATUS_ID) {
		*out_signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE;
		return true;
	}
#endif
	return find_signature(data, data_type_id, false, out_signature);
}

// Copy the transfer for the subscribers, which run after canard_mtx is released.
static void queue_rx(struct dronecan_data *data, const CanardRxTransfer *t)
{
	uint64_t signature;
	uint16_t len = t->payload_len;

	bool request = t->transfer_type == CanardTransferTypeRequest;

	if (len > sizeof(data->rx_payload) ||
	    !find_signature(data, t->data_type_id, request, &signature)) {
		return;
	}
	for (uint16_t i = 0; i < len; i++) {
		canardDecodeScalar(t, i * 8U, 8, false, &data->rx_payload[i]);
	}
	data->rx_info = (struct dronecan_transfer){
		.source_node_id = t->source_node_id,
		.data_type_id = t->data_type_id,
		.transfer_id = t->transfer_id,
		.priority = t->priority,
		.payload = data->rx_payload,
		.payload_len = len,
		.timestamp_ms = t->timestamp_usec / 1000U,
	};
	data->rx_request = request;
	data->rx_ready = true;
}

static void dronecan_on_reception(CanardInstance *ins, CanardRxTransfer *transfer)
{
	struct dronecan_data *data = ins->user_reference;

	queue_rx(data, transfer); // first: the handlers below may release the payload

	// Message and service IDs are separate numbers: the handlers below are for messages
	if (transfer->transfer_type != CanardTransferTypeBroadcast) {
		return;
	}

	switch (transfer->data_type_id) {
#ifdef CONFIG_DRONECAN_NODE_TABLE
	case UAVCAN_PROTOCOL_NODESTATUS_ID:
		node_status_update(data, transfer);
		break;
#endif
#ifdef CONFIG_DRONECAN_DNIA_SERVER
	case UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID:
		dnia_handle(data, transfer);
#ifdef CONFIG_DRONECAN_DNIA_CLIENT
		dnia_client_handle(data, transfer);
#endif
		break;
#elif defined(CONFIG_DRONECAN_DNIA_CLIENT)
	case UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID:
		dnia_client_handle(data, transfer);
		break;
#endif
	default:
		break;
	}
}

// Call the subscribers of the queued transfer. No lock is held while they run.
static void dispatch_rx(const struct device *dev)
{
	struct dronecan_data *data = dev->data;
	sys_snode_t *node;

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	for (node = sys_slist_peek_head(&data->subs); node != NULL; node = sys_slist_peek_next(node)) {
		struct dronecan_subscription *sub = CONTAINER_OF(node, struct dronecan_subscription, node);
		dronecan_rx_cb_t cb = sub->cb;
		void *user_data = sub->user_data;

		if (sub->data_type_id != data->rx_info.data_type_id) {
			continue;
		}
		data->in_flight = sub;
		k_mutex_unlock(&data->sub_mtx);

		cb(dev, &data->rx_info, user_data);

		k_mutex_lock(&data->sub_mtx, K_FOREVER);
		data->in_flight = NULL;
		k_condvar_broadcast(&data->sub_cv);
	}
	k_mutex_unlock(&data->sub_mtx);
}

BUILD_ASSERT(CONFIG_DRONECAN_MAX_SERVICE_RESPONSE <= UINT16_MAX,
	     "the handler gets the response size as 16 bits");

// Queue the response to a request and wake the sender.
static int send_response(struct dronecan_data *data,
			 const struct dronecan_transfer *req,
			 uint64_t signature,
			 const void *response,
			 uint16_t len)
{
	// the response carries the request's ID
	uint8_t transfer_id = req->transfer_id;
	int16_t ret;

	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	ret = canardRequestOrRespond(&data->canard, req->source_node_id,
				     signature, req->data_type_id,
				     &transfer_id, req->priority,
				     CanardResponse, response, len);
	k_mutex_unlock(&data->canard_mtx);

	if (ret < 0) {
		data->stats.svc_errors++;
		LOG_DBG("response failed: %d", ret);
		return -ENOMEM;
	}
	data->stats.svc_responses++;
	k_work_submit_to_queue(&data->tx_workq, &data->tx_work);
	return 0;
}

// Call the handler of the queued request and send its response. No lock is held while it runs.
static void dispatch_service(const struct device *dev)
{
	struct dronecan_data *data = dev->data;
	const struct dronecan_transfer *req = &data->rx_info;
	struct dronecan_service *svc;
	dronecan_service_cb_t cb = NULL;
	void *user_data = NULL;
	uint64_t signature = 0;
	int len;

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	SYS_SLIST_FOR_EACH_CONTAINER(&data->services, svc, node) {
		if (svc->data_type_id == req->data_type_id) {
			cb = svc->cb;
			user_data = svc->user_data;
			signature = svc->signature;
			data->in_flight = svc;
			break;
		}
	}
	k_mutex_unlock(&data->sub_mtx);
	if (cb == NULL) {
		return; // unregistered since it was accepted
	}

	data->stats.svc_requests++;
	len = cb(dev, req, data->svc_response, sizeof(data->svc_response), user_data);

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	data->in_flight = NULL;
	k_condvar_broadcast(&data->sub_cv);
	k_mutex_unlock(&data->sub_mtx);

	if (len == DRONECAN_SERVICE_DEFERRED) {
		return; // the handler answers later
	}

	if (len < 0 || len > sizeof(data->svc_response)) {
		data->stats.svc_errors++;
		return;
	}
	send_response(data, req, signature, data->svc_response, len);
}

// TX path

// Move queued libcanard frames into Zephyr frames. Call with canard_mtx held.
static int drain_tx(struct dronecan_data *data, struct can_frame *out, int max)
{
	int n = 0;

	while (n < max) {
		const CanardCANFrame *cf = canardPeekTxQueue(&data->canard);

		if (cf == NULL) {
			break;
		}
		out[n] = (struct can_frame){
			.id = cf->id & CANARD_CAN_EXT_ID_MASK,
			.flags = CAN_FRAME_IDE,
			.dlc = can_bytes_to_dlc(cf->data_len),
		};
		memcpy(out[n].data, cf->data, cf->data_len);
		canardPopTxQueue(&data->canard);
		n++;
	}
	return n;
}

static void tx_done_cb(const struct device *can, int error, void *user_data)
{
	struct dronecan_data *data = user_data;

	ARG_UNUSED(can);
	data->tx_status = error;
	k_sem_give(&data->tx_done);
}

// Drop the frames libcanard has queued. Call with canard_mtx held.
static int drop_tx(struct dronecan_data *data)
{
	int n = 0;

	while (canardPeekTxQueue(&data->canard) != NULL) {
		canardPopTxQueue(&data->canard);
		n++;
	}
	return n;
}

// One frame at a time. Without an ACK the frame is dropped after a timeout instead of blocking.
static void tx_work_handler(struct k_work *work)
{
	struct dronecan_data *data = CONTAINER_OF(work, struct dronecan_data, tx_work);
	const struct dronecan_config *cfg = data->dev->config;
	struct can_frame frames[CONFIG_DRONECAN_TX_DRAIN_MAX];
	int n;

	if (data->tx_stuck && k_sem_take(&data->tx_done, K_NO_WAIT) == 0) {
		data->tx_stuck = false;
		if (data->tx_status == 0) {
			data->stats.tx++;
		} else {
			data->stats.tx_err++;
		}
		LOG_INF("%s: the CAN bus answers again", data->dev->name);
	}

	do {
		k_mutex_lock(&data->canard_mtx, K_FOREVER);
		if (data->tx_stuck) {
			data->stats.tx_err += drop_tx(data);
			k_mutex_unlock(&data->canard_mtx);
			return;
		}
		n = drain_tx(data, frames, ARRAY_SIZE(frames));
		k_mutex_unlock(&data->canard_mtx);

		for (int i = 0; i < n; i++) {
			int ret = can_send(cfg->can_bus[0], &frames[i],
					   K_MSEC(CONFIG_DRONECAN_TX_TIMEOUT_MS), tx_done_cb, data);

			if (ret != 0) {
				data->stats.tx_err++;
				LOG_DBG("can_send failed: %d", ret);
				continue;
			}

			if (k_sem_take(&data->tx_done, K_MSEC(CONFIG_DRONECAN_TX_ACK_TIMEOUT_MS)) != 0) {
				data->tx_stuck = true;
				data->stats.tx_err += n - i - 1;
				k_mutex_lock(&data->canard_mtx, K_FOREVER);
				data->stats.tx_err += drop_tx(data);
				k_mutex_unlock(&data->canard_mtx);
				LOG_WRN("%s: no ACK on the CAN bus, dropping frames until it answers",
					data->dev->name);
				return;
			}

			if (data->tx_status == 0) {
				data->stats.tx++;
			} else {
				data->stats.tx_err++;
			}
		}
	} while (n == ARRAY_SIZE(frames));
}

// RX path

static void rx_thread_fn(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	const struct dronecan_config *cfg = dev->config;
	struct dronecan_data *data = dev->data;
	struct can_frame frame;

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		// Fails (-ENOMSG) when dronecan_stop() purges the queue while we wait.
		if (k_msgq_get(cfg->rx_msgq, &frame, K_FOREVER) != 0) {
			continue;
		}

		if (!atomic_get(&data->started) || (frame.flags & CAN_FRAME_RTR) != 0U) {
			continue;
		}

		CanardCANFrame cf = {
			.id = frame.id | CANARD_CAN_FRAME_EFF,
			.data_len = can_dlc_to_bytes(frame.dlc),
			.iface_id = 0, // TODO: interface index when multi-bus lands
		};

		memcpy(cf.data, frame.data, cf.data_len);
		LOG_DBG("rx id=0x%08x len=%u tail=0x%02x", frame.id, cf.data_len,
			cf.data_len > 0 ? cf.data[cf.data_len - 1] : 0);
		LOG_HEXDUMP_DBG(cf.data, cf.data_len, "rx data");

		k_mutex_lock(&data->canard_mtx, K_FOREVER);
		canardHandleRxFrame(&data->canard, &cf, canard_time_usec());
		bool tx_pending = canardPeekTxQueue(&data->canard) != NULL;

		k_mutex_unlock(&data->canard_mtx);

		if (tx_pending) {
			k_work_submit_to_queue(&data->tx_workq, &data->tx_work);
		}

		if (data->rx_ready) {
			data->rx_ready = false;
			if (data->rx_request) {
				dispatch_service(dev);
			} else {
				dispatch_rx(dev);
			}
		}
	}
}

// Housekeeping

static const struct dronecan_msg_desc node_status_desc = {
	.id = UAVCAN_PROTOCOL_NODESTATUS_ID,
	.signature = UAVCAN_PROTOCOL_NODESTATUS_SIGNATURE,
	.max_size = UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE,
};

// Call with canard_mtx, keeps health, mode and vendor status consistent.
static void node_status_fill(struct dronecan_data *data, struct uavcan_protocol_NodeStatus *ns)
{
	ns->health = data->health;
	ns->mode = data->mode;
	ns->vendor_specific_status_code = data->vendor_status;
	ns->uptime_sec = k_uptime_get_32() / 1000U;
}

// Broadcasts NodeStatus and drops stale partial transfers.
static void hk_thread_fn(void *p1, void *p2, void *p3)
{
	const struct device *dev = p1;
	struct dronecan_data *data = dev->data;
	int64_t next = k_uptime_get();

	ARG_UNUSED(p2);
	ARG_UNUSED(p3);

	while (true) {
		next += CONFIG_DRONECAN_NODE_STATUS_PERIOD_MS;
		k_sleep(K_TIMEOUT_ABS_MS(next));

		if (!atomic_get(&data->started)) {
			continue;
		}

		struct uavcan_protocol_NodeStatus ns = {0};
		uint8_t buf[UAVCAN_PROTOCOL_NODESTATUS_MAX_SIZE];
		uint8_t node_id;

		k_mutex_lock(&data->canard_mtx, K_FOREVER);
		node_id = canardGetLocalNodeID(&data->canard);
		node_status_fill(data, &ns);
		canardCleanupStaleTransfers(&data->canard, canard_time_usec());
		k_mutex_unlock(&data->canard_mtx);

#ifdef CONFIG_DRONECAN_NODE_TABLE
		expire_nodes(data);
#endif

		if (node_id == DRONECAN_NODE_ID_ANON) {
			continue; // anonymous nodes must not broadcast NodeStatus
		}

		uint32_t len = uavcan_protocol_NodeStatus_encode(&ns, buf);
		int ret = dronecan_broadcast(dev, &node_status_desc, DRONECAN_PRIORITY_LOW, buf,
					     len);

		if (ret != 0) {
			LOG_DBG("NodeStatus broadcast failed: %d", ret); // e.g. stopped meanwhile
		}
	}
}

// GetNodeInfo
#ifdef CONFIG_DRONECAN_SERVICE_GET_NODE_INFO
#if CONFIG_DRONECAN_HW_PID != 0
#define HW_PID CONFIG_DRONECAN_HW_PID
#elif defined(CONFIG_CDC_ACM_SERIAL_PID)
#define HW_PID CONFIG_CDC_ACM_SERIAL_PID
#elif defined(CONFIG_USB_DEVICE_PID)
#define HW_PID CONFIG_USB_DEVICE_PID
#else
#error "No product ID for the hardware version: set DRONECAN_HW_PID"
#endif

BUILD_ASSERT(sizeof(CONFIG_DRONECAN_NODE_NAME) > 1 && sizeof(CONFIG_DRONECAN_NODE_NAME) <= 81,
		"DRONECAN_NODE_NAME has 1 to 80 characters");

static const struct dronecan_msg_desc node_info_desc = {
	.id = UAVCAN_PROTOCOL_GETNODEINFO_ID,
	.signature = UAVCAN_PROTOCOL_GETNODEINFO_SIGNATURE,
	.max_size = UAVCAN_PROTOCOL_GETNODEINFO_REQUEST_MAX_SIZE,
};

static int node_info_cb(const struct device *dev, const struct dronecan_transfer *request,
			void *response, uint16_t response_size, void *user_data)
{
	struct dronecan_data *data = dev->data;
	struct uavcan_protocol_GetNodeInfoResponse rsp = {0};
	uint8_t buf[UAVCAN_PROTOCOL_GETNODEINFO_RESPONSE_MAX_SIZE];
	uint32_t len;
	int ret;

	ARG_UNUSED(request);
	ARG_UNUSED(user_data);

	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	node_status_fill(data, &rsp.status);
	k_mutex_unlock(&data->canard_mtx);

	rsp.software_version.major = DRONECAN_SW_MAJOR;
	rsp.software_version.minor = DRONECAN_SW_MINOR;
	if (DRONECAN_SW_VCS_COMMIT != 0) {
		rsp.software_version.optional_field_flags =
			UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT;
		rsp.software_version.vcs_commit = DRONECAN_SW_VCS_COMMIT;
	}

	rsp.hardware_version.major = HW_PID >> 8;
	rsp.hardware_version.minor = HW_PID & 0xFF;
	ret = node_unique_id(rsp.hardware_version.unique_id);
	if (ret != 0) {
		return ret;
	}

	rsp.name.len = sizeof(CONFIG_DRONECAN_NODE_NAME) - 1;
	memcpy(rsp.name.data, CONFIG_DRONECAN_NODE_NAME, rsp.name.len);

	len = uavcan_protocol_GetNodeInfoResponse_encode(&rsp, buf);
	if (len > response_size) {
		return -ENOSPC;
	}
	memcpy(response, buf, len);
	return len;
}
#endif

// RestartNode
#ifdef CONFIG_DRONECAN_SERVICE_RESTART_NODE
static const struct dronecan_msg_desc restart_desc = {
	.id = UAVCAN_PROTOCOL_RESTARTNODE_ID,
	.signature = UAVCAN_PROTOCOL_RESTARTNODE_SIGNATURE,
	.max_size = UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE,
};

#define RESTART_MAGIC_LEN 5

// The magic number is a uint40, least significant byte first.
static uint64_t read_magic_num(const uint8_t *p)
{
	return (uint64_t)p[0] | (uint64_t)p[1] << 8 | (uint64_t)p[2] << 16 | (uint64_t)p[3] << 24 |
		(uint64_t)p[4] << 32;
}

void __weak dronecan_restart_now(const struct device *dev)
{
	ARG_UNUSED(dev);
	sys_reboot(SYS_REBOOT_COLD);
}

static void restart_work_fn(struct k_work *work)
{
	struct dronecan_data *data =
		CONTAINER_OF(k_work_delayable_from_work(work), struct dronecan_data, restart_work);
	const struct dronecan_config *cfg = data->dev->config;

	LOG_WRN("%s on %s: restarting...", data->dev->name, cfg->can_bus[0]->name);
	dronecan_restart_now(data->dev);
}

void dronecan_set_restart_handler(const struct device *dev, dronecan_restart_cb_t cb,
				  void *user_data)
{
	struct dronecan_data *data = dev->data;

	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	data->restart_cb = cb;
	data->restart_user_data = user_data;
	k_mutex_unlock(&data->canard_mtx);
}

static int restart_service_cb(const struct device *dev, const struct dronecan_transfer *request,
			      void *response, uint16_t response_size, void *user_data)
{
	const struct dronecan_config *cfg = dev->config;
	struct dronecan_data *data = dev->data;
	struct uavcan_protocol_RestartNodeResponse rsp = {0};
	uint8_t buf[UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE];
	dronecan_restart_cb_t cb;
	void *cb_data;
	uint32_t len;
	int ret;

	ARG_UNUSED(user_data);

	// Request is too short / different magic number -> wrong
	if (request->payload_len >= RESTART_MAGIC_LEN &&
	    read_magic_num(request->payload) == UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER) {
		// Magic number matches
		k_mutex_lock(&data->canard_mtx, K_FOREVER);
		cb = data->restart_cb;
		cb_data = data->restart_user_data;
		k_mutex_unlock(&data->canard_mtx);

		ret = (cb == NULL) ? 0 : cb(dev, cb_data);
		if (ret == 0) {
			rsp.ok = true;
			LOG_WRN("%s on %s: restart requested by node %u, in %d ms", dev->name,
				cfg->can_bus[0]->name, request->source_node_id,
				CONFIG_DRONECAN_RESTART_DELAY_MS);
			// A second request while one is pending keeps the first time
			k_work_schedule(&data->restart_work,
					K_MSEC(CONFIG_DRONECAN_RESTART_DELAY_MS));
		} else {
			LOG_INF("%s on %s: restart requested by node %u, refused: %d", dev->name,
				cfg->can_bus[0]->name, request->source_node_id, ret);
		}
	}

	len = uavcan_protocol_RestartNodeResponse_encode(&rsp, buf);
	if (len > response_size) {
		return -ENOSPC;
	}
	memcpy(response, buf, len);
	return len;
}
#endif // CONFIG_DRONECAN_SERVICE_RESTART_NODE

// Init

static int dronecan_init(const struct device *dev)
{
	const struct dronecan_config *cfg = dev->config;
	struct dronecan_data *data = dev->data;
	const struct k_work_queue_config qcfg = {.name = "dronecan_tx"};

	data->dev = dev;

	k_mutex_init(&data->lifecycle_mtx);
	k_mutex_init(&data->canard_mtx);
	k_mutex_init(&data->table_mtx);
	k_mutex_init(&data->sub_mtx);
	k_condvar_init(&data->sub_cv);
	sys_slist_init(&data->subs);
	sys_slist_init(&data->services);
	k_sem_init(&data->tx_done, 0, 1);
#ifdef CONFIG_DRONECAN_DNIA_CLIENT
	k_sem_init(&data->dnia_cl.answer, 0, 1);
#endif

	data->health = DRONECAN_HEALTH_OK;
	data->mode = DRONECAN_MODE_INITIALIZATION;

	// The threads live as long as the device: start/stop only gate the traffic.
	k_work_init(&data->tx_work, tx_work_handler);
	k_work_queue_init(&data->tx_workq);
	k_work_queue_start(&data->tx_workq, cfg->tx_stack, cfg->tx_stack_size,
			   CONFIG_DRONECAN_THREAD_PRIORITY, &qcfg);

	k_thread_create(&data->rx_thread, cfg->rx_stack, cfg->rx_stack_size, rx_thread_fn,
			(void *)dev, NULL, NULL, CONFIG_DRONECAN_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&data->rx_thread, "dronecan_rx");

	k_thread_create(&data->hk_thread, cfg->hk_stack, cfg->hk_stack_size, hk_thread_fn,
			(void *)dev, NULL, NULL, CONFIG_DRONECAN_THREAD_PRIORITY, 0, K_NO_WAIT);
	k_thread_name_set(&data->hk_thread, "dronecan_hk");

	LOG_DBG("%s: node %u on %s, arena %zu bytes", dev->name, cfg->node_id,
		cfg->can_bus[0]->name, cfg->arena_size);

#ifdef CONFIG_DRONECAN_SERVICE_GET_NODE_INFO
	int ret = dronecan_register_service(dev, &data->node_info, &node_info_desc, node_info_cb,
					    NULL);
	if (ret != 0) {
		LOG_ERR("%s: GetNodeInfo registration failed: %d", dev->name, ret);
		return ret;
	}
#endif
#ifdef CONFIG_DRONECAN_SERVICE_RESTART_NODE
	k_work_init_delayable(&data->restart_work, restart_work_fn);
	{
		int rret = dronecan_register_service(dev, &data->restart, &restart_desc,
						     restart_service_cb, NULL);

		if (rret != 0) {
			LOG_ERR("%s: RestartNode registration failed: %d", dev->name, rret);
			return rret;
		}
	}
#endif
#ifdef CONFIG_DRONECAN_SERVICE_PARAM
	{
		int pret = dronecan_param_register(dev);

		if (pret != 0) {
			LOG_ERR("%s: GetSet registration failed: %d", dev->name, pret);
			return pret;
		}
	}
#endif

	return 0;
}

// Lifecycle

int dronecan_start(const struct device *dev)
{
	const struct dronecan_config *cfg = dev->config;
	struct dronecan_data *data = dev->data;
	const struct device *can = cfg->can_bus[0];
	static const struct can_filter filter = {.id = 0, .mask = 0, .flags = CAN_FILTER_IDE};
	int ret;

	k_mutex_lock(&data->lifecycle_mtx, K_FOREVER);

	if (atomic_get(&data->started)) {
		ret = -EALREADY;
		goto out;
	}
	if (!device_is_ready(can)) {
		ret = -ENODEV;
		goto out;
	}

	// The bitrate comes from the controller's devicetree node, classic CAN only.
	ret = can_set_mode(can, IS_ENABLED(CONFIG_DRONECAN_LOOPBACK_MODE) ? CAN_MODE_LOOPBACK
									 : CAN_MODE_NORMAL);
	if (ret != 0 && ret != -EBUSY) { // -EBUSY: someone else already started it
		LOG_ERR("can_set_mode failed: %d", ret);
		goto out;
	}

	ret = can_add_rx_filter_msgq(can, cfg->rx_msgq, &filter);
	if (ret < 0) {
		LOG_ERR("can_add_rx_filter_msgq failed: %d", ret);
		goto out;
	}
	data->rx_filter_id = ret;

	ret = can_start(can);
	if (ret == 0) {
		data->owns_controller = true;
	} else if (ret == -EALREADY) {
		data->owns_controller = false;
	} else {
		LOG_ERR("can_start failed: %d", ret);
		can_remove_rx_filter(can, data->rx_filter_id);
		goto out;
	}

	memset(&data->stats, 0, sizeof(data->stats));
#ifdef CONFIG_DRONECAN_NODE_TABLE
	k_mutex_lock(&data->table_mtx, K_FOREVER);
	memset(data->node_table, 0, sizeof(data->node_table));
	k_mutex_unlock(&data->table_mtx);
#endif
	data->tx_stuck = false;
	k_sem_reset(&data->tx_done);

	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	canardInit(&data->canard, cfg->arena, cfg->arena_size, dronecan_on_reception,
		   dronecan_should_accept, data);
	if (cfg->node_id != DRONECAN_NODE_ID_ANON) {
		canardSetLocalNodeID(&data->canard, cfg->node_id);
	}
	memset(data->pub, 0, sizeof(data->pub));
	data->num_pub = 0;
#ifdef CONFIG_DRONECAN_DNIA_SERVER
	memset(&data->dnia, 0, sizeof(data->dnia));
#endif
#ifdef CONFIG_DRONECAN_DNIA_CLIENT
	data->dnia_cl.active = false;
#endif
	data->mode = DRONECAN_MODE_OPERATIONAL;
	k_mutex_unlock(&data->canard_mtx);

#ifdef CONFIG_DRONECAN_SERVICE_PARAM
	(void)dronecan_param_start(dev);
#endif

	atomic_set(&data->started, 1);

	if (cfg->node_id == DRONECAN_NODE_ID_ANON) {
		LOG_WRN("%s: node ID 0 (anonymous): no NodeStatus is sent until the node has an ID%s",
			dev->name,
			IS_ENABLED(CONFIG_DRONECAN_DNIA_CLIENT) ? ", call dronecan_dnia_request()" : "");
	}
	ret = 0;
out:
	k_mutex_unlock(&data->lifecycle_mtx);
	return ret;
}

int dronecan_stop(const struct device *dev)
{
	const struct dronecan_config *cfg = dev->config;
	struct dronecan_data *data = dev->data;
	const struct device *can = cfg->can_bus[0];
	struct k_work_sync sync;
	int ret = 0;

	k_mutex_lock(&data->lifecycle_mtx, K_FOREVER);

	if (!atomic_get(&data->started)) {
		ret = -EALREADY;
		goto out;
	}

	atomic_set(&data->started, 0);
	can_remove_rx_filter(can, data->rx_filter_id);
	k_msgq_purge(cfg->rx_msgq);
	k_work_flush(&data->tx_work, &sync); // let queued frames go out first

	if (data->owns_controller) {
		ret = can_stop(can);
		if (ret == -EALREADY) {
			ret = 0;
		}
		data->owns_controller = false;
	}
	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	data->mode = DRONECAN_MODE_OFFLINE;
	k_mutex_unlock(&data->canard_mtx);
out:
	k_mutex_unlock(&data->lifecycle_mtx);
	return ret;
}

uint8_t dronecan_get_node_id(const struct device *dev)
{
	const struct dronecan_config *cfg = dev->config;
	struct dronecan_data *data = dev->data;
	uint8_t id = cfg->node_id;

	if (atomic_get(&data->started)) {
		k_mutex_lock(&data->canard_mtx, K_FOREVER);
		id = canardGetLocalNodeID(&data->canard);
		k_mutex_unlock(&data->canard_mtx);
	}
	return id;
}

// Node status

int dronecan_set_health(const struct device *dev, uint8_t health)
{
	struct dronecan_data *data = dev->data;

	if (health > DRONECAN_HEALTH_CRITICAL) {
		return -EINVAL;
	}
	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	data->health = health;
	k_mutex_unlock(&data->canard_mtx);
	return 0;
}

int dronecan_set_mode(const struct device *dev, uint8_t mode)
{
	struct dronecan_data *data = dev->data;

	if (mode > DRONECAN_MODE_SOFTWARE_UPDATE && mode != DRONECAN_MODE_OFFLINE) {
		return -EINVAL; // the DSDL defines 0-3 and 7
	}
	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	data->mode = mode;
	k_mutex_unlock(&data->canard_mtx);
	return 0;
}

int dronecan_set_vendor_status(const struct device *dev, uint16_t status)
{
	struct dronecan_data *data = dev->data;

	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	data->vendor_status = status;
	k_mutex_unlock(&data->canard_mtx);
	return 0;
}

// Publish

// Persistent transfer ID for a message type. Call with canard_mtx held.
static uint8_t *transfer_id_for(struct dronecan_data *data, uint16_t id)
{
	for (uint8_t i = 0; i < data->num_pub; i++) {
		if (data->pub[i].id == id) {
			return &data->pub[i].transfer_id;
		}
	}
	if (data->num_pub >= ARRAY_SIZE(data->pub)) {
		return NULL;
	}
	data->pub[data->num_pub].id = id;
	data->pub[data->num_pub].transfer_id = 0;
	return &data->pub[data->num_pub++].transfer_id;
}

int dronecan_broadcast(const struct device *dev, const struct dronecan_msg_desc *desc,
		       enum dronecan_priority p, const void *payload, uint16_t len)
{
	struct dronecan_data *data = dev->data;
	uint8_t *tid;
	int16_t ret;

	if (desc == NULL || (payload == NULL && len > 0) || len > desc->max_size) {
		return -EINVAL;
	}
	if (!atomic_get(&data->started)) {
		return -ENETDOWN;
	}

	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	tid = transfer_id_for(data, desc->id);
	if (tid == NULL) {
		ret = -CANARD_ERROR_OUT_OF_MEMORY;
	} else {
		ret = canardBroadcast(&data->canard, desc->signature, desc->id, tid, (uint8_t)p,
				      payload, len);
	}
	k_mutex_unlock(&data->canard_mtx);

	if (ret < 0) {
		switch (-ret) {
		case CANARD_ERROR_INVALID_ARGUMENT:
			return -EINVAL;
		case CANARD_ERROR_OUT_OF_MEMORY:
			return -ENOMEM;
		case CANARD_ERROR_NODE_ID_NOT_SET:
			return -EPERM;
		default:
			return -EIO;
		}
	}

	k_work_submit_to_queue(&data->tx_workq, &data->tx_work);
	return 0; // queued: transmission errors show up in the statistics
}

// DNIA client

#ifdef CONFIG_DRONECAN_DNIA_CLIENT
#define DNIA_PART_LEN 6 // unique ID bytes per request: anonymous transfers carry at most 7 bytes

static const struct dronecan_msg_desc dnia_desc = {
	.id = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_ID,
	.signature = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_SIGNATURE,
	.max_size = UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE,
};

static int dnia_send_part(const struct device *dev, const uint8_t *uid, uint8_t sent, uint8_t len)
{
	struct uavcan_protocol_dynamic_node_id_Allocation req = {0};
	uint8_t buf[UAVCAN_PROTOCOL_DYNAMIC_NODE_ID_ALLOCATION_MAX_SIZE];

	req.first_part_of_unique_id = sent == 0;
	req.unique_id.len = len;
	memcpy(req.unique_id.data, uid + sent, len);
	return dronecan_broadcast(dev, &dnia_desc, DRONECAN_PRIORITY_LOW, buf,
				  uavcan_protocol_dynamic_node_id_Allocation_encode(&req, buf));
}

// One handshake: the unique ID goes out in parts, each of them repeated back by the allocator.
static int dnia_attempt(const struct device *dev, const uint8_t *uid)
{
	struct dronecan_data *data = dev->data;
	struct dnia_client *c = &data->dnia_cl;
	uint8_t sent = 0;

	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	memcpy(c->uid, uid, DNIA_UID_LEN);
	c->echoed = 0;
	c->granted = 0;
	c->active = true;
	k_sem_reset(&c->answer);
	k_mutex_unlock(&data->canard_mtx);

	while (sent < DNIA_UID_LEN) {
		uint8_t len = MIN(DNIA_PART_LEN, DNIA_UID_LEN - sent);
		bool last = sent + len == DNIA_UID_LEN;
		k_timepoint_t end = sys_timepoint_calc(K_MSEC(CONFIG_DRONECAN_DNIA_CLIENT_STAGE_TIMEOUT_MS));
		int ret = dnia_send_part(dev, uid, sent, len);

		if (ret != 0) {
			return ret;
		}

		// The allocator repeats the bytes it has, then the last part gets the node ID
		while (true) {
			uint8_t echoed, granted;

			if (k_sem_take(&c->answer, sys_timepoint_timeout(end)) != 0) {
				return -ETIMEDOUT;
			}
			if (!atomic_get(&data->started)) {
				return -ECANCELED;
			}
			k_mutex_lock(&data->canard_mtx, K_FOREVER);
			echoed = c->echoed;
			granted = c->granted;
			k_mutex_unlock(&data->canard_mtx);

			if (granted != 0) {
				return granted;
			}
			if (!last && echoed == sent + len) {
				break;
			}
		}
		sent += len;
	}
	return -ETIMEDOUT;
}

int dronecan_dnia_request(const struct device *dev, k_timeout_t timeout)
{
	struct dronecan_data *data = dev->data;
	struct dnia_client *c = &data->dnia_cl;
	uint8_t uid[DNIA_UID_LEN] = {0};
	k_timepoint_t end = sys_timepoint_calc(timeout);
	int ret;

	if (!atomic_get(&data->started)) {
		return -ENETDOWN;
	}
	if (dronecan_get_node_id(dev) != DRONECAN_NODE_ID_ANON) {
		return -EALREADY;
	}
	if (!atomic_cas(&c->busy, 0, 1)) {
		return -EBUSY;
	}

	ret = node_unique_id(uid);
	if (ret != 0) {
		goto out;
	}

	while (true) {
		ret = dnia_attempt(dev, uid);
		if (ret > 0) {
			k_mutex_lock(&data->canard_mtx, K_FOREVER);
			canardSetLocalNodeID(&data->canard, ret);
			k_mutex_unlock(&data->canard_mtx);
			LOG_INF("%s: node ID %d granted", dev->name, ret);
			ret = 0;
			break;
		}
		if (ret != -ETIMEDOUT) {
			break;
		}
		if (sys_timepoint_expired(end)) {
			break;
		}

		// Two nodes starting together would repeat the same collision: wait 0.6-1 s, a bit
		// different on each node. The unique ID is mixed in, so no random generator is needed.
		k_sleep(K_MSEC(600 + (k_cycle_get_32() ^ sys_get_be32(uid)) % 401));
		if (!atomic_get(&data->started)) {
			ret = -ECANCELED;
			break;
		}
	}
out:
	k_mutex_lock(&data->canard_mtx, K_FOREVER);
	c->active = false;
	k_mutex_unlock(&data->canard_mtx);
	atomic_clear(&c->busy);
	return ret;
}
#else
int dronecan_dnia_request(const struct device *dev, k_timeout_t timeout)
{
	ARG_UNUSED(dev);
	ARG_UNUSED(timeout);
	return -ENOTSUP;
}
#endif

// Queries

int dronecan_get_node(const struct device *dev, uint8_t id, struct dronecan_node_entry *out)
{
#ifdef CONFIG_DRONECAN_NODE_TABLE
	struct dronecan_data *data = dev->data;

	if (out == NULL || id >= DRONECAN_MAX_NODES) {
		return -EINVAL;
	}
	k_mutex_lock(&data->table_mtx, K_FOREVER);
	*out = data->node_table[id];
	k_mutex_unlock(&data->table_mtx);
	return 0;
#else
	ARG_UNUSED(dev);
	ARG_UNUSED(id);
	ARG_UNUSED(out);
	return -ENOTSUP;
#endif
}

void dronecan_get_stats(const struct device *dev, struct dronecan_stats *out)
{
	struct dronecan_data *data = dev->data;
	const struct dronecan_config *cfg = dev->config;
	struct can_bus_err_cnt err = {0};

	*out = data->stats; // counters are not read atomically

	if (can_get_state(cfg->can_bus[0], &out->can_state, &err) == 0) {
		out->can_tx_errors = err.tx_err_cnt;
		out->can_rx_errors = err.rx_err_cnt;
	}

	if (atomic_get(&data->started)) {
		k_mutex_lock(&data->canard_mtx, K_FOREVER);
		CanardPoolAllocatorStatistics s = canardGetPoolAllocatorStatistics(&data->canard);

		k_mutex_unlock(&data->canard_mtx);

		out->mem_capacity = s.capacity_blocks;
		out->mem_current = s.current_usage_blocks;
		out->mem_peak = s.peak_usage_blocks;
	}
}

int dronecan_subscribe(const struct device *dev, struct dronecan_subscription *sub,
		       const struct dronecan_msg_desc *desc, dronecan_rx_cb_t cb, void *user_data)
{
	struct dronecan_data *data = dev->data;
	sys_snode_t *node;

	if (sub == NULL || desc == NULL || cb == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	SYS_SLIST_FOR_EACH_NODE(&data->subs, node) {
		if (node == &sub->node) {
			k_mutex_unlock(&data->sub_mtx);
			return -EALREADY;
		}
	}
	sub->data_type_id = desc->id;
	sub->signature = desc->signature;
	sub->cb = cb;
	sub->user_data = user_data;
	sys_slist_append(&data->subs, &sub->node);
	k_mutex_unlock(&data->sub_mtx);
	return 0;
}

int dronecan_unsubscribe(const struct device *dev, struct dronecan_subscription *sub)
{
	struct dronecan_data *data = dev->data;

	if (sub == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	if (!sys_slist_find_and_remove(&data->subs, &sub->node)) {
		k_mutex_unlock(&data->sub_mtx);
		return -ENOENT;
	}
	while (data->in_flight == sub) {
		k_condvar_wait(&data->sub_cv, &data->sub_mtx, K_FOREVER);
	}
	k_mutex_unlock(&data->sub_mtx);
	return 0;
}

int dronecan_register_service(const struct device *dev, struct dronecan_service *svc,
			      const struct dronecan_msg_desc *desc, dronecan_service_cb_t cb,
			      void *user_data)
{
	struct dronecan_data *data = dev->data;
	struct dronecan_service *other;

	if (svc == NULL || desc == NULL || cb == NULL || desc->id > 255) { // service IDs are 8 bit
		return -EINVAL;
	}

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	SYS_SLIST_FOR_EACH_CONTAINER(&data->services, other, node) {
		if (other == svc) {
			k_mutex_unlock(&data->sub_mtx);
			return -EALREADY;
		}
		if (other->data_type_id == desc->id) {
			k_mutex_unlock(&data->sub_mtx);
			return -EEXIST;
		}
	}
	svc->data_type_id = desc->id;
	svc->signature = desc->signature;
	svc->cb = cb;
	svc->user_data = user_data;
	sys_slist_append(&data->services, &svc->node);
	k_mutex_unlock(&data->sub_mtx);
	return 0;
}

int dronecan_unregister_service(const struct device *dev, struct dronecan_service *svc)
{
	struct dronecan_data *data = dev->data;

	if (svc == NULL) {
		return -EINVAL;
	}

	k_mutex_lock(&data->sub_mtx, K_FOREVER);
	if (!sys_slist_find_and_remove(&data->services, &svc->node)) {
		k_mutex_unlock(&data->sub_mtx);
		return -ENOENT;
	}
	while (data->in_flight == svc) {
		k_condvar_wait(&data->sub_cv, &data->sub_mtx, K_FOREVER);
	}
	k_mutex_unlock(&data->sub_mtx);
	return 0;
}

int dronecan_service_respond(const struct device *dev,
			     const struct dronecan_transfer *request,
			     const void *response, uint16_t len)
{
	struct dronecan_data *data = dev->data;
	uint64_t signature;

	if (request == NULL || (response == NULL && len > 0)) {
		return -EINVAL;
	}
	if (len > CONFIG_DRONECAN_MAX_SERVICE_RESPONSE) {
		return -EMSGSIZE;
	}
	if (!atomic_get(&data->started)) {
		return -ENOTCONN;
	}
	if (!find_signature(data, request->data_type_id, true, &signature)) {
		return -ENOENT;
	}

	return send_response(data, request, signature, response, len);
}

// Instances

#define DRONECAN_CAN_BUS(node_id, prop, idx) DEVICE_DT_GET(DT_PHANDLE_BY_IDX(node_id, prop, idx))

#define DRONECAN_DEFINE(n)                                                                         \
	BUILD_ASSERT(DT_INST_PROP_LEN(n, can_buses) == 1,                                          \
		     "only one CAN bus per DroneCAN node is supported for now");                   \
	BUILD_ASSERT(DT_INST_PROP(n, node_id) <= 127, "node-id must be 0..127");                   \
	BUILD_ASSERT(DT_INST_PROP(n, mem_blocks) > 0, "mem-blocks must be > 0");                   \
                                                                                                   \
	/* 8-byte aligned: CanardRxState holds a uint64_t, unaligned faults on Cortex-M7 */        \
	static uint8_t dronecan_arena_##n[DT_INST_PROP(n, mem_blocks) * CANARD_MEM_BLOCK_SIZE]     \
		__aligned(8);                                                                      \
	CAN_MSGQ_DEFINE(dronecan_rx_msgq_##n, CONFIG_DRONECAN_RX_MSGQ_SIZE);                       \
	static K_THREAD_STACK_DEFINE(dronecan_rx_stack_##n, CONFIG_DRONECAN_RX_STACK_SIZE);        \
	static K_THREAD_STACK_DEFINE(dronecan_tx_stack_##n, CONFIG_DRONECAN_TX_STACK_SIZE);        \
	static K_THREAD_STACK_DEFINE(dronecan_hk_stack_##n,                                        \
				     CONFIG_DRONECAN_HOUSEKEEPING_STACK_SIZE);                     \
                                                                                                   \
	static struct dronecan_data dronecan_data_##n;                                             \
	static const struct dronecan_config dronecan_config_##n = {                                \
		.can_bus = {DT_INST_FOREACH_PROP_ELEM_SEP(n, can_buses, DRONECAN_CAN_BUS, (,))},  \
		.num_ifaces = DT_INST_PROP_LEN(n, can_buses),                                      \
		.node_id = DT_INST_PROP(n, node_id),                                               \
		.arena = dronecan_arena_##n,                                                       \
		.arena_size = sizeof(dronecan_arena_##n),                                          \
		.rx_msgq = &dronecan_rx_msgq_##n,                                                  \
		.rx_stack = dronecan_rx_stack_##n,                                                 \
		.rx_stack_size = K_THREAD_STACK_SIZEOF(dronecan_rx_stack_##n),                     \
		.tx_stack = dronecan_tx_stack_##n,                                                 \
		.tx_stack_size = K_THREAD_STACK_SIZEOF(dronecan_tx_stack_##n),                     \
		.hk_stack = dronecan_hk_stack_##n,                                                 \
		.hk_stack_size = K_THREAD_STACK_SIZEOF(dronecan_hk_stack_##n),                     \
	};                                                                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, dronecan_init, NULL, &dronecan_data_##n, &dronecan_config_##n,    \
			      POST_KERNEL, CONFIG_DRONECAN_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(DRONECAN_DEFINE)
