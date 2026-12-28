/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_MODULES_DRONECAN_DRONECAN_H_
#define ZEPHYR_MODULES_DRONECAN_DRONECAN_H_

#include <stdint.h>
#include <stdbool.h>
#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/can.h>
#include <zephyr/sys/slist.h>

#ifdef __cplusplus
extern "C" {
#endif // __cplusplus

// Constants
#define DRONECAN_NODE_ID_ANON		0
#define DRONECAN_HEALTH_OK		0
#define DRONECAN_HEALTH_WARNING		1
#define DRONECAN_HEALTH_ERROR		2
#define DRONECAN_HEALTH_CRITICAL	3
#define DRONECAN_MODE_OPERATIONAL	0
#define DRONECAN_MODE_INITIALIZATION	1
#define DRONECAN_MODE_MAINTENANCE	2
#define DRONECAN_MODE_SOFTWARE_UPDATE	3
#define DRONECAN_MODE_OFFLINE		7

// DroneCAN Transfer priority (libcanard)
enum dronecan_priority {
	DRONECAN_PRIORITY_HIGHEST = 0,
	DRONECAN_PRIORITY_HIGH    = 8,
	DRONECAN_PRIORITY_MEDIUM  = 16,
	DRONECAN_PRIORITY_LOW     = 24,
	DRONECAN_PRIORITY_LOWEST  = 31,
};

// Message Descriptor
struct dronecan_msg_desc {
	uint16_t id;
	uint64_t signature;
	uint16_t max_size;
};

// Abstraction from CanardRxTransfer
struct dronecan_transfer {
	uint8_t source_node_id;
	uint16_t data_type_id;
	uint8_t transfer_id;
	uint8_t priority;
	const uint8_t *payload;
	uint16_t payload_len;
	int64_t timestamp_ms;
};

// Callback to receive packages.
typedef void (*dronecan_rx_cb_t)(const struct device *dev,
				 const struct dronecan_transfer *t,
				 void *user_data);

// DroneCAN subscription
struct dronecan_subscription {
	sys_snode_t node;
	uint16_t data_type_id;
	uint64_t signature;
	dronecan_rx_cb_t cb;
	void *user_data;
};

// A handler returns this when it cannot answer yet, see dronecan_service_cb_t
#define DRONECAN_SERVICE_DEFERRED (-EINPROGRESS)

// Handler of a service. Fills the response (at most response_size bytes) and returns its
// length, or a negative errno to send no response.
// A handler that cannot answer yet returns DRONECAN_SERVICE_DEFERRED. It has to copy the request
// (struct dronecan_transfer, the payload is not kept), and answer with dronecan_service_respond()
// when it is done. Meanwhile the node keeps handling other requests.
typedef int (*dronecan_service_cb_t)(const struct device *dev,
				     const struct dronecan_transfer *request, void *response,
				     uint16_t response_size, void *user_data);

// DroneCAN service
struct dronecan_service {
	sys_snode_t node;
	uint16_t data_type_id;
	uint64_t signature;
	dronecan_service_cb_t cb;
	void *user_data;
};

struct dronecan_stats {
	uint32_t tx;		// NodeStatus frames sent
	uint32_t tx_err;	// can_send() failures
	uint32_t rx_ns;		// NodeStatus frames received
	uint32_t alloc_rx;	// allocation frames received
	uint32_t alloc_s1;	// handshakes stage 1 handled
	uint32_t alloc_s2;	// handshakes stage 2 handled
	uint32_t alloc_s3;	// handshakes stage 3 handled (final)
	uint32_t alloc_grant;	// grants sent
	uint8_t  last_grant_id;

	// libcanard memory pool
	uint32_t mem_capacity;	// total blocks in arena
	uint32_t mem_current;	// blocks in use right now
	uint32_t mem_peak;	// peak blocks ever used

	uint32_t svc_requests;	// service requests handed to a handler
	uint32_t svc_responses;	// responses queued
	uint32_t svc_errors;	// requests without a response (handler error, no memory)

	// CAN controller, read when asked
	enum can_state can_state;
	uint8_t can_tx_errors;	// transmit error counter
	uint8_t can_rx_errors;	// receive error counter
};

struct dronecan_node_entry {
	bool active;
	uint32_t last_seen_ms;
	uint32_t uptime_sec;
	uint8_t health;
	uint8_t mode;
	uint16_t vendor_status;
};

// Lifecycle related functions
int dronecan_start(const struct device *dev);
int dronecan_stop(const struct device *dev);
uint8_t dronecan_get_node_id(const struct device *dev);

// NodeStatus related functions
int dronecan_set_health(const struct device *dev, uint8_t health);
int dronecan_set_mode(const struct device *dev, uint8_t mode);
int dronecan_set_vendor_status(const struct device *dev, uint16_t status);

// Publish into CAN Bus
int dronecan_broadcast(const struct device *dev, const struct dronecan_msg_desc *desc,
		       enum dronecan_priority p, const void *payload, uint16_t len);

// Un/Subscribe for a topic from DroneCAN node.
int dronecan_subscribe(const struct device *dev, struct dronecan_subscription *sub,
		       const struct dronecan_msg_desc *desc, dronecan_rx_cb_t cb, void *user_data);
int dronecan_unsubscribe(const struct device *dev, struct dronecan_subscription *sub);

// Un/Register the handler of a service. One handler per service ID.
int dronecan_register_service(const struct device *dev, struct dronecan_service *svc,
			      const struct dronecan_msg_desc *desc, dronecan_service_cb_t cb,
			      void *user_data);
int dronecan_unregister_service(const struct device *dev, struct dronecan_service *svc);

// Answer a request whose handler returned DRONECAN_SERVICE_DEFERRED, from any thread. The request
// is the copy the handler kept. Returns -ENOENT if the service was unregistered meanwhile,
// -ENOTCONN if the node is stopped and -EMSGSIZE if the response is too large.
int dronecan_service_respond(const struct device *dev, const struct dronecan_transfer *request,
			     const void *response, uint16_t len);

// Node table and statistics
int dronecan_get_node(const struct device *dev, uint8_t id, struct dronecan_node_entry *out);
void dronecan_get_stats(const struct device *dev, struct dronecan_stats *out);

// Blocks until an allocator grants this anonymous node an ID, and uses it.
int dronecan_dnia_request(const struct device *dev, k_timeout_t timeout);

#ifdef CONFIG_DRONECAN_SERVICE_RESTART_NODE

// Called in the receive thread when a RestartNode request is received and the magic number matches.
// Returns:
// 0 -> accept: the node answers ok and restarts after CONFIG_DRONECAN_RESTART_DELAY_MS
// -ERRNO -> refuse: the node answers ok = false and does not restart
// Once accepted, the restart is not cancelled, not even by dronecan_stop().
typedef int (*dronecan_restart_cb_t)(const struct device *dev, void *user_data);

// Sets the callback that accepts or refuses a restart. Without one, the node always accepts.
void dronecan_set_restart_handler(const struct device *dev, dronecan_restart_cb_t cb,
				  void *user_data);

// The restart function, called after the delay. Restarts the MCU.
// Defined as weak, so a board or a test can replace it.
void dronecan_restart_now(const struct device *dev);
#endif // CONFIG_DRONECAN_SERVICE_RESTART_NODE

#ifdef CONFIG_DRONECAN_SERVICE_PARAM

// The value of a parameter by name, once the node has started: -ENOENT if the node has no such
// parameter, -EINVAL if it is of another type.
int dronecan_get_param_int(const struct device *dev, const char *name, int32_t *value);
int dronecan_get_param_real(const struct device *dev, const char *name, float *value);
int dronecan_get_param_bool(const struct device *dev, const char *name, bool *value);

enum dronecan_param_opcode {
	DRONECAN_PARAM_SAVE,
	DRONECAN_PARAM_ERASE,
};

// Called in the receive thread when a client asks to save or erase the parameters. 0 accepts, and
// -ERRNO refuses: the node answers ok = false and does nothing. Without one, it always accepts.
typedef int (*dronecan_param_cb_t)(const struct device *dev, enum dronecan_param_opcode op,
				   void *user_data);
void dronecan_set_param_handler(const struct device *dev, dronecan_param_cb_t cb,
				void *user_data);
#endif // CONFIG_DRONECAN_SERVICE_PARAM

#ifdef __cplusplus
}
#endif // __cplusplus

#endif // ZEPHYR_MODULES_DRONECAN_DRONECAN_H_
