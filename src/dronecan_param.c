/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT zephyr_dronecan

#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/settings/settings.h>
#include <zephyr/sys/crc.h>
#include <zephyr/sys/util.h>
#include <zephyr/version.h>

#include <canard.h>
#include <dronecan.h>
#include <uavcan.protocol.param.ExecuteOpcode.h>
#include <uavcan.protocol.param.GetSet.h>

#include "dronecan_param.h"
#include "dronecan_param_known.h"

LOG_MODULE_DECLARE(dronecan, CONFIG_DRONECAN_LOG_LEVEL);

// Name of the read-only parameter that every node has, it names the stack the node runs
#define PARAM_STACK_NAME "DRONECAN_STACK"

// The version comes from git, see the CMakeLists.txt of the module
#ifndef DRONECAN_STACK_VERSION
#define DRONECAN_STACK_VERSION "unknown"
#endif

// What DRONECAN_STACK says, so that anyone who lists the parameters of a node can tell it runs
// zephyr-dronecan: the version of the module and the version of Zephyr under it
#define PARAM_STACK_VALUE									\
	"zephyr-dronecan " DRONECAN_STACK_VERSION ", Zephyr " KERNEL_VERSION_STRING

BUILD_ASSERT(sizeof(PARAM_STACK_VALUE) <= 129,
	     "the value of DRONECAN_STACK has over 128 characters");

// The type of each default sensor attribute
#define PARAM_TYPE_SAMPLING_FREQUENCY	DRONECAN_PARAM_REAL
#define PARAM_TYPE_OVERSAMPLING		DRONECAN_PARAM_INTEGER
#define PARAM_TYPE_FULL_SCALE		DRONECAN_PARAM_REAL
#define PARAM_TYPE_OFFSET		DRONECAN_PARAM_REAL
#define PARAM_TYPE_LOWER_THRESH		DRONECAN_PARAM_REAL
#define PARAM_TYPE_UPPER_THRESH		DRONECAN_PARAM_REAL
#define PARAM_TYPE_HYSTERESIS		DRONECAN_PARAM_REAL

// The attributes of a sensor child that does not list them explicitly
// X is called for each of them as:
// X(child, ch idx, attr, "attr_name", listed).
#define PARAM_ATTRS_ALL(X, child, cidx) \
	X(child, cidx, SAMPLING_FREQUENCY, "sampling_frequency", 0) 				\
	X(child, cidx, OVERSAMPLING, "oversampling", 0) 					\
	X(child, cidx, FULL_SCALE, "full_scale", 0) 						\
	X(child, cidx, OFFSET, "offset", 0) 							\
	X(child, cidx, LOWER_THRESH, "lower_thresh", 0) 					\
	X(child, cidx, UPPER_THRESH, "upper_thresh", 0) 					\
	X(child, cidx, HYSTERESIS, "hysteresis", 0)

// <child name>.<ch>.<attr>
#define PARAM_SENSOR_NAME(child, cidx, attr_str)						\
	DT_NODE_FULL_NAME(child) "." DT_PROP_BY_IDX(child, channels, cidx) "." attr_str

// Table entry of an attribute, channel, sensor
#define PARAM_SENSOR_ENTRY(child, cidx, ATTR, attr_str, is_listed)				\
	{											\
		.name = PARAM_SENSOR_NAME(child, cidx, attr_str),				\
		.type = UTIL_CAT(PARAM_TYPE_, ATTR),						\
		.listed = is_listed,								\
		.sensor = DEVICE_DT_GET(DT_PHANDLE(child, sensor)),				\
		.chan = UTIL_CAT(SENSOR_CHAN_, DT_STRING_UPPER_TOKEN_BY_IDX(child, channels, cidx)), \
		.attr = UTIL_CAT(SENSOR_ATTR_, ATTR),						\
	},

// Build time check of the same entry
#define PARAM_SENSOR_CHECK(child, cidx, ATTR, attr_str, is_listed)				\
	BUILD_ASSERT(sizeof(PARAM_SENSOR_NAME(child, cidx, attr_str)) - 1 <=			\
			     DRONECAN_PARAM_NAME_MAX,						\
		     "parameter name is longer than 92 characters");

#define PARAM_SENSOR_ATTR_LISTED(child, prop, aidx, X, cidx)					\
	X(child, cidx, DT_STRING_UPPER_TOKEN_BY_IDX(child, attributes, aidx),			\
	  DT_PROP_BY_IDX(child, attributes, aidx), 1)

// X for each attribute of a channel.
#define PARAM_SENSOR_CHANNEL(child, prop, cidx, X)						\
	COND_CODE_1(DT_NODE_HAS_PROP(child, attributes),					\
		    (DT_FOREACH_PROP_ELEM_SEP_VARGS(child, attributes, PARAM_SENSOR_ATTR_LISTED, \
						    (), X, cidx)),				\
		    (PARAM_ATTRS_ALL(X, child, cidx)))

#define PARAM_VALUE(child, prop)								\
	{.val1 = DT_PROP_BY_IDX(child, prop, 0), .val2 = DT_PROP_BY_IDX(child, prop, 1)}

#define PARAM_LIMIT(child, prop, flag, field)							\
	COND_CODE_1(DT_NODE_HAS_PROP(child, prop),						\
		    (.flag = true, .field = PARAM_VALUE(child, prop),), ())

// Table entry of an extra parameter
#define PARAM_EXTRA_ENTRY(child)								\
	{											\
		.name = DT_PROP(child, param_name),						\
		.type = UTIL_CAT(DRONECAN_PARAM_, DT_STRING_UPPER_TOKEN(child, type)),		\
		.def = PARAM_VALUE(child, default_value),					\
		PARAM_LIMIT(child, min_value, has_min, min)					\
		PARAM_LIMIT(child, max_value, has_max, max)					\
	},

// A value as millionths, to compare them at build time
#define PARAM_MICRO(child, prop)								\
	((int64_t)DT_PROP_BY_IDX(child, prop, 0) * 1000000 + DT_PROP_BY_IDX(child, prop, 1))

#define PARAM_EXTRA_CHECK(child)								\
	BUILD_ASSERT(sizeof(DT_PROP(child, param_name)) - 1 <= DRONECAN_PARAM_NAME_MAX,		\
		     "parameter name is longer than 92 characters");				\
	BUILD_ASSERT(__builtin_strcmp(DT_PROP(child, param_name), PARAM_STACK_NAME) != 0,	\
		     "param-name is a name that every node has");				\
	BUILD_ASSERT(DT_PROP_LEN(child, default_value) == 2,					\
		     "default-value needs two cells: <val1 val2>");				\
	COND_CODE_1(DT_NODE_HAS_PROP(child, min_value),						\
		    (BUILD_ASSERT(DT_PROP_LEN(child, min_value) == 2,				\
				  "min-value needs two cells: <val1 val2>");			\
		     BUILD_ASSERT(PARAM_MICRO(child, min_value) <= 				\
					  PARAM_MICRO(child, default_value),			\
				  "min-value is above the default");), ())			\
	COND_CODE_1(DT_NODE_HAS_PROP(child, max_value),						\
		    (BUILD_ASSERT(DT_PROP_LEN(child, max_value) == 2,				\
				  "max-value needs two cells: <val1 val2>");			\
		     BUILD_ASSERT(PARAM_MICRO(child, default_value) <=				\
					  PARAM_MICRO(child, max_value),			\
				  "max-value is below the default");), ())

// <child name>.<channel>.<attribute>, for a sensor that gets its channels from the known table
#define PARAM_KNOWN_NAME(child, chan_str, attr_str)						\
	DT_NODE_FULL_NAME(child) "." chan_str "." attr_str

// Table entry of an attribute of a channel of a sensor with a known driver
#define PARAM_KNOWN_ENTRY(child, CHAN, chan_str, ATTR, attr_str)				\
	{											\
		.name = PARAM_KNOWN_NAME(child, chan_str, attr_str),				\
		.type = UTIL_CAT(PARAM_TYPE_, ATTR),						\
		.listed = true,									\
		.sensor = DEVICE_DT_GET(DT_PHANDLE(child, sensor)),				\
		.chan = UTIL_CAT(SENSOR_CHAN_, CHAN),						\
		.attr = UTIL_CAT(SENSOR_ATTR_, ATTR),						\
	},

// Build time check of the same entry
#define PARAM_KNOWN_CHECK(child, CHAN, chan_str, ATTR, attr_str)				\
	BUILD_ASSERT(sizeof(PARAM_KNOWN_NAME(child, chan_str, attr_str)) - 1 <=			\
			     DRONECAN_PARAM_NAME_MAX,						\
		     "parameter name is longer than 92 characters");

// K for each attribute of the known driver of the sensor of a child, if it has one
#define PARAM_KNOWN_MATCH(compat, child, K)							\
	COND_CODE_1(DT_NODE_HAS_COMPAT(DT_PHANDLE(child, sensor), compat),			\
		    (UTIL_CAT(PARAM_KNOWN_, compat)(child, K)), ())

// An expression that is true if the sensor of a child is one the module knows
#define PARAM_IS_KNOWN(compat, child) DT_NODE_HAS_COMPAT(DT_PHANDLE(child, sensor), compat) ||

// What each child of the node gives. X is the macro for the entries of a sensor child that lists
// its channels, K the one for a sensor child that takes them from the known table.
#define PARAM_CHILD(child, X, K)								\
	COND_CODE_1(DT_NODE_HAS_COMPAT(child, zephyr_dronecan_sensor),				\
		    (COND_CODE_1(DT_NODE_HAS_PROP(child, channels),				\
				 (DT_FOREACH_PROP_ELEM_VARGS(child, channels,			\
							     PARAM_SENSOR_CHANNEL, X)),		\
				 (PARAM_KNOWN_COMPATS(PARAM_KNOWN_MATCH, child, K)))),		\
		    (COND_CODE_1(DT_NODE_HAS_COMPAT(child, zephyr_dronecan_param),		\
				 (PARAM_EXTRA_ENTRY(child)), ())))

#define PARAM_CHILD_CHECK(child)								\
	COND_CODE_1(DT_NODE_HAS_COMPAT(child, zephyr_dronecan_sensor),				\
		    (BUILD_ASSERT(DT_NODE_HAS_PROP(child, channels) ||				\
				  (PARAM_KNOWN_COMPATS(PARAM_IS_KNOWN, child) 0),		\
				  "a zephyr,dronecan-sensor needs channels, unless its sensor is "	\
				  "one the module knows");					\
		     BUILD_ASSERT(DT_NODE_HAS_PROP(child, channels) ||				\
				  !DT_NODE_HAS_PROP(child, attributes),				\
				  "attributes need channels");					\
		     COND_CODE_1(DT_NODE_HAS_PROP(child, channels),				\
				 (DT_FOREACH_PROP_ELEM_VARGS(child, channels,			\
							     PARAM_SENSOR_CHANNEL,		\
							     PARAM_SENSOR_CHECK)),		\
				 (PARAM_KNOWN_COMPATS(PARAM_KNOWN_MATCH, child,			\
						      PARAM_KNOWN_CHECK)))),			\
		    (COND_CODE_1(DT_NODE_HAS_COMPAT(child, zephyr_dronecan_param),		\
				 (PARAM_EXTRA_CHECK(child)), ())))

// Two extra parameters cannot have the same name
#define PARAM_DUP_INNER(other, child)								\
	COND_CODE_1(DT_NODE_HAS_COMPAT(other, zephyr_dronecan_param),				\
		    (COND_CODE_1(DT_NODE_HAS_STATUS(other, okay),				\
				 (BUILD_ASSERT(DT_DEP_ORD(child) >= DT_DEP_ORD(other) ||	\
					       __builtin_strcmp(DT_PROP(child, param_name),	\
									DT_PROP(other, param_name)) != 0, \
					       "two zephyr,dronecan-param have the same param-name");), \
				 ())),								\
		    ())

#define PARAM_DUP_OUTER(child)									\
	COND_CODE_1(DT_NODE_HAS_COMPAT(child, zephyr_dronecan_param),				\
		     (DT_FOREACH_CHILD_VARGS(DT_PARENT(child), PARAM_DUP_INNER, child)), ())

// What a node has after probing
struct dronecan_param_state {
	struct sensor_value def;
	struct sensor_value value; // of an extra parameter
};

struct dronecan_param_table {
	const struct device *dev;
	const struct dronecan_param *params;
	struct dronecan_param_state *state;
	uint16_t *active; // indexes in params of the parameters the node has
	uint16_t num;
	uint16_t num_active;
	bool probed; // the sensors were probed by the first start of the node
	bool storage; // the settings have a storage
	struct dronecan_service getset;
	struct dronecan_service execute;
	struct k_spinlock lock;
	dronecan_param_cb_t handler; // lock
	void *handler_data; // lock
};

#define PARAM_INSTANCE(n)									\
	DT_FOREACH_CHILD_STATUS_OKAY(DT_DRV_INST(n), PARAM_CHILD_CHECK)				\
	DT_FOREACH_CHILD_STATUS_OKAY(DT_DRV_INST(n), PARAM_DUP_OUTER)				\
	/* The last entry has no name, so that the table is never empty */			\
	static const struct dronecan_param dronecan_params_##n[] = {				\
		DT_FOREACH_CHILD_STATUS_OKAY_VARGS(DT_DRV_INST(n), PARAM_CHILD,			\
						   PARAM_SENSOR_ENTRY, PARAM_KNOWN_ENTRY){0}};			\
	static struct dronecan_param_state dronecan_param_state_##n[ARRAY_SIZE(dronecan_params_##n)]; \
	static uint16_t dronecan_param_active_##n[ARRAY_SIZE(dronecan_params_##n)];		\
	static struct dronecan_param_table dronecan_param_table_##n = {				\
		.dev = DEVICE_DT_INST_GET(n),							\
		.params = dronecan_params_##n,							\
		.state = dronecan_param_state_##n,						\
		.active = dronecan_param_active_##n,						\
		.num = ARRAY_SIZE(dronecan_params_##n) - 1,					\
	};

DT_INST_FOREACH_STATUS_OKAY(PARAM_INSTANCE)

#define PARAM_TABLE_PTR(n) &dronecan_param_table_##n,

static struct dronecan_param_table *const tables[] = {DT_INST_FOREACH_STATUS_OKAY(PARAM_TABLE_PTR)};

static struct dronecan_param_table *table_of(const struct device *dev)
{
	for (size_t i = 0; i < ARRAY_SIZE(tables); i++) {
		if (tables[i]->dev == dev) {
			return tables[i];
		}
	}
	return NULL;
}

static const struct dronecan_param builtin[] = {
	{.name = PARAM_STACK_NAME, .type = DRONECAN_PARAM_STRING, .read_only = true},
};

static bool name_in_use(const struct dronecan_param_table *t, const char *name)
{
	for (uint16_t i = 0; i < t->num_active; i++) {
		if (strcmp(t->params[t->active[i]].name, name) == 0) {
			return true;
		}
	}
	return false;
}

int dronecan_param_init(const struct device *dev)
{
	struct dronecan_param_table *t = table_of(dev);

	if (t == NULL) {
		return -EINVAL;
	}

	t->num_active = 0;
	for (uint16_t i = 0; i < t->num; i++) {
		const struct dronecan_param *p = &t->params[i];
		struct sensor_value def = p->def;
		int ret;

		// The build stops two extra parameters with the same name. What is left are the
		// names a sensor child gives twice, from a channel or an attribute listed twice.
		if (name_in_use(t, p->name)) {
			LOG_ERR("%s: parameter %s is declared twice, the first one is kept",
				dev->name, p->name);
			continue;
		}

		if (p->sensor != NULL) {
			if (!device_is_ready(p->sensor)) {
				LOG_WRN("%s: %s is not ready, no parameter %s", dev->name,
					p->sensor->name, p->name);
				continue;
			}
			// The driver tells if it has the attribute: it answers or it does not
			ret = sensor_attr_get(p->sensor, p->chan, p->attr, &def);
			if (ret != 0) {
				if (p->listed) {
					LOG_WRN("%s: %s does not give %s: %d", dev->name,
						p->sensor->name, p->name, ret);
				} else {
					LOG_DBG("%s: no parameter %s: %d", dev->name, p->name,
						ret);
				}
				continue;
			}
		}

		t->state[i].def = def;
		t->state[i].value = def;
		t->active[t->num_active++] = i;
	}

	LOG_INF("%s: %u parameters", dev->name, t->num_active);
	return 0;
}

uint16_t dronecan_param_count(const struct device *dev)
{
	struct dronecan_param_table *t = table_of(dev);

	return (t == NULL) ? 0 : t->num_active + ARRAY_SIZE(builtin);
}

const struct dronecan_param *dronecan_param_get(const struct device *dev, uint16_t index,
						struct sensor_value *def)
{
	struct dronecan_param_table *t = table_of(dev);

	if (t == NULL || index >= t->num_active + ARRAY_SIZE(builtin)) {
		return NULL;
	}
	if (index >= t->num_active) {
		if (def != NULL) {
			memset(def, 0, sizeof(*def));
		}
		return &builtin[index - t->num_active];
	}
	if (def != NULL) {
		*def = t->state[t->active[index]].def;
	}
	return &t->params[t->active[index]];
}

int dronecan_param_find(const struct device *dev, const char *name)
{
	struct dronecan_param_table *t = table_of(dev);

	if (t == NULL || name == NULL) {
		return -ENOENT;
	}
	for (uint16_t i = 0; i < t->num_active; i++) {
		if (strcmp(t->params[t->active[i]].name, name) == 0) {
			return i;
		}
	}
	for (uint16_t i = 0; i < ARRAY_SIZE(builtin); i++) {
		if (strcmp(builtin[i].name, name) == 0) {
			return t->num_active + i;
		}
	}

	return -ENOENT;
}

int dronecan_param_read(const struct device *dev, uint16_t index, struct sensor_value *val)
{
	struct dronecan_param_table *t = table_of(dev);
	const struct dronecan_param *p;

	if (t == NULL || index >= t->num_active + ARRAY_SIZE(builtin) || val == NULL) {
		return -EINVAL;
	}
	if (index >= t->num_active) {
		return -ENOTSUP;
	}

	p = &t->params[t->active[index]];
	if (p->sensor != NULL) {
		return sensor_attr_get(p->sensor, p->chan, p->attr, val);
	}

	*val = t->state[t->active[index]].value;
	return 0;
}

int dronecan_param_read_string(const struct device *dev, uint16_t index, char *buf, size_t size)
{
	static const char stack[] = PARAM_STACK_VALUE;
	struct dronecan_param_table *t = table_of(dev);

	if (t == NULL || index < t->num_active || index >= t->num_active + ARRAY_SIZE(builtin) ||
	    buf == NULL) {
		return -EINVAL;
	}
	if (size < sizeof(stack)) {
		return -ENOSPC;
	}
	memcpy(buf, stack, sizeof(stack));
	return sizeof(stack) - 1;
}

int dronecan_param_write(const struct device *dev, uint16_t index, const struct sensor_value *val)
{
	struct dronecan_param_table *t = table_of(dev);
	const struct dronecan_param *p;
	int64_t v;

	if (t == NULL || index >= t->num_active + ARRAY_SIZE(builtin) || val == NULL) {
		return -EINVAL;
	}
	if (index >= t->num_active) {
		return -EPERM;
	}

	p = &t->params[t->active[index]];
	if (p->sensor != NULL) {
		return sensor_attr_set(p->sensor, p->chan, p->attr, val);
	}

	v = (int64_t)val->val1 * 1000000 + val->val2;
	if ((p->has_min && v < (int64_t)p->min.val1 * 1000000 + p->min.val2) ||
	    (p->has_max && v > (int64_t)p->max.val1 * 1000000 + p->max.val2)) {
		return -ERANGE;
	}
	t->state[t->active[index]].value = *val;
	return 0;
}

// GetSet

static const struct dronecan_msg_desc getset_desc = {
	.id = UAVCAN_PROTOCOL_PARAM_GETSET_ID,
	.signature = UAVCAN_PROTOCOL_PARAM_GETSET_SIGNATURE,
	.max_size = UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE,
};

// A value of a parameter, for the response
static void value_fill(struct uavcan_protocol_param_Value *v, uint8_t type,
		       const struct sensor_value *sv)
{
	switch (type) {
	case DRONECAN_PARAM_INTEGER:
		v->union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
		v->integer_value = sv->val1;
		break;
	case DRONECAN_PARAM_REAL:
		v->union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE;
		v->real_value = sensor_value_to_float(sv);
		break;
	case DRONECAN_PARAM_BOOLEAN:
		v->union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE;
		v->boolean_value = (sv->val1 != 0);
		break;
	}
}

// A limit of a parameter, for the response. Limits are not for booleans.
static void limit_fill(struct uavcan_protocol_param_NumericValue *n, uint8_t type,
		       const struct sensor_value *sv)
{
	switch (type) {
	case DRONECAN_PARAM_INTEGER:
		n->union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
		n->integer_value = sv->val1;
		break;
	case DRONECAN_PARAM_REAL:
		n->union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_REAL_VALUE;
		n->real_value = sensor_value_to_float(sv);
		break;
	}
}

// The value a client sends, as the value of a parameter of a type. An integer is fine for a real
// parameter, any other type that does not fit is refused.
static int value_parse(const struct uavcan_protocol_param_Value *v, uint8_t type,
		       struct sensor_value *out)
{
	out->val2 = 0;

	switch (type) {
	case DRONECAN_PARAM_INTEGER:
	case DRONECAN_PARAM_REAL:
		if (v->union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE) {
			if (v->integer_value < INT32_MIN || v->integer_value > INT32_MAX) {
				return -ERANGE;
			}
			out->val1 = (int32_t)v->integer_value;
			return 0;
		}
		if (type == DRONECAN_PARAM_REAL &&
		    v->union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE) {
			return sensor_value_from_float(out, v->real_value);
		}
		return -EINVAL;
	case DRONECAN_PARAM_BOOLEAN:
		if (v->union_tag != UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE) {
			return -EINVAL;
		}
		out->val1 = (v->boolean_value != 0);
		return 0;
	}
	return -EINVAL;
}

static int getset_cb(const struct device *dev, const struct dronecan_transfer *request,
		     void *response, uint16_t response_size, void *user_data)
{
	struct uavcan_protocol_param_GetSetRequest req;
	struct uavcan_protocol_param_GetSetResponse rsp = {0};
	uint8_t buf[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];
	char name[DRONECAN_PARAM_NAME_MAX + 1];
	const struct dronecan_param *p;
	struct sensor_value def, cur, set;
	uint32_t len;
	int index;
	int ret;

	ARG_UNUSED(user_data);

	// The decoder wants a CanardRxTransfer. The registry gives the payload in one piece, which
	// libcanard reads like a single frame as long as there is no middle and no tail, for any
	// length.
	CanardRxTransfer view = {
		.payload_head = request->payload,
		.payload_len = request->payload_len,
		.data_type_id = request->data_type_id,
		.transfer_id = request->transfer_id,
		.source_node_id = request->source_node_id,
	};

	if (uavcan_protocol_param_GetSetRequest_decode(&view, &req)) {
		return -EINVAL;
	}

	// The name wins over the index
	if (req.name.len > 0) {
		memcpy(name, req.name.data, req.name.len);
		name[req.name.len] = '\0';
		index = dronecan_param_find(dev, name);
	} else {
		index = (req.index < dronecan_param_count(dev)) ? req.index : -ENOENT;
	}

	p = (index >= 0) ? dronecan_param_get(dev, index, &def) : NULL;
	if (p == NULL) {
		// No such parameter: no name, no value
		goto encode;
	}

	if (req.value.union_tag != UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY) {
		// The answer shows the value, so a value that is refused only leaves it as it was
		ret = p->read_only ? -EPERM : value_parse(&req.value, p->type, &set);
		if (ret == 0) {
			ret = dronecan_param_write(dev, index, &set);
		}
		if (ret != 0) {
			LOG_DBG("%s: %s not set: %d", dev->name, p->name, ret);
		}
	}

	rsp.name.len = strlen(p->name);
	memcpy(rsp.name.data, p->name, rsp.name.len);
	if (p->type == DRONECAN_PARAM_STRING) {
		ret = dronecan_param_read_string(dev, index, (char *)rsp.value.string_value.data,
						 sizeof(rsp.value.string_value.data));
		if (ret < 0) {
			return ret;
		}
		rsp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_STRING_VALUE;
		rsp.value.string_value.len = ret;
		rsp.default_value = rsp.value;
		goto encode;
	}

	ret = dronecan_param_read(dev, index, &cur);
	if (ret != 0) {
		return ret;
	}
	value_fill(&rsp.value, p->type, &cur);
	value_fill(&rsp.default_value, p->type, &def);
	if (p->has_min) {
		limit_fill(&rsp.min_value, p->type, &p->min);
	}
	if (p->has_max) {
		limit_fill(&rsp.max_value, p->type, &p->max);
	}

encode:
	len = uavcan_protocol_param_GetSetResponse_encode(&rsp, buf);
	if (len > response_size) {
		return -ENOSPC;
	}
	memcpy(response, buf, len);
	return len;
}

// Application interface

static int get_value(const struct device *dev, const char *name, enum dronecan_param_type type,
		     struct sensor_value *val)
{
	int index = dronecan_param_find(dev, name);

	if (index < 0) {
		return -ENOENT;
	}
	if (dronecan_param_get(dev, index, NULL)->type != type) {
		return -EINVAL;
	}
	return dronecan_param_read(dev, index, val);
}

int dronecan_get_param_int(const struct device *dev, const char *name, int32_t *value)
{
	struct sensor_value val;
	int ret = get_value(dev, name, DRONECAN_PARAM_INTEGER, &val);

	if (ret == 0) {
		*value = val.val1;
	}
	return ret;
}

int dronecan_get_param_real(const struct device *dev, const char *name, float *value)
{
	struct sensor_value val;
	int ret = get_value(dev, name, DRONECAN_PARAM_REAL, &val);

	if (ret == 0) {
		*value = sensor_value_to_float(&val);
	}
	return ret;
}

int dronecan_get_param_bool(const struct device *dev, const char *name, bool *value)
{
	struct sensor_value val;
	int ret = get_value(dev, name, DRONECAN_PARAM_BOOLEAN, &val);

	if (ret == 0) {
		*value = (val.val1 != 0);
	}
	return ret;
}

void dronecan_set_param_handler(const struct device *dev, dronecan_param_cb_t cb,
				void *user_data)
{
	struct dronecan_param_table *t = table_of(dev);

	if (t == NULL) {
		return;
	}
	K_SPINLOCK(&t->lock) {
		t->handler = cb;
		t->handler_data = user_data;
	}
}

// ExecuteOpcode

static const struct dronecan_msg_desc execute_desc = {
	.id = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_ID,
	.signature = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_SIGNATURE,
	.max_size = UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE,
};

// A request for the storage thread
struct storage_request {
	const struct device *dev;
	struct dronecan_transfer transfer; // the payload is not kept, and not needed
	uint8_t opcode;
	int64_t argument;
};

K_MSGQ_DEFINE(storage_queue, sizeof(struct storage_request), CONFIG_DRONECAN_STORAGE_QUEUE_SIZE,
	      __alignof__(struct storage_request));

static void execute_respond(const struct device *dev, const struct dronecan_transfer *transfer,
			    int64_t argument, bool ok)
{
	struct uavcan_protocol_param_ExecuteOpcodeResponse rsp = {.argument = argument, .ok = ok};
	uint8_t buf[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
	uint32_t len = uavcan_protocol_param_ExecuteOpcodeResponse_encode(&rsp, buf);
	int ret = dronecan_service_respond(dev, transfer, buf, len);

	if (ret != 0) {
		LOG_WRN("%s: no answer to ExecuteOpcode: %d", dev->name, ret);
	}
}

static void storage_thread_fn(void *a, void *b, void *c)
{
	struct storage_request r;

	while (k_msgq_get(&storage_queue, &r, K_FOREVER) == 0) {
		bool save = (r.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE);
		int ret = save ? dronecan_param_save(r.dev) : dronecan_param_erase(r.dev);

		if (ret == 0) {
			LOG_INF("%s: parameters %s", r.dev->name, save ? "saved" : "erased");
		} else {
			LOG_ERR("%s: parameters not %s: error %d", r.dev->name,
				save ? "saved" : "erased", ret);
		}
		execute_respond(r.dev, &r.transfer, r.argument, ret == 0);
	}
}

K_THREAD_DEFINE(dronecan_storage, CONFIG_DRONECAN_STORAGE_STACK_SIZE, storage_thread_fn, NULL, NULL,
		NULL, CONFIG_DRONECAN_THREAD_PRIORITY + 1, 0, 0);

static bool storage_accepted(const struct device *dev, enum dronecan_param_opcode op)
{
	struct dronecan_param_table *t = table_of(dev);
	dronecan_param_cb_t cb;
	void *cb_data;
	int ret = 0;

	K_SPINLOCK(&t->lock) {
		cb = t->handler;
		cb_data = t->handler_data;
	}
	if (cb != NULL) {
		ret = cb(dev, op, cb_data);
		if (ret != 0) {
			LOG_INF("%s: parameters %s refused: %d", dev->name,
				(op == DRONECAN_PARAM_SAVE) ? "save" : "erase", ret);
		}
	}
	return ret == 0;
}

static int execute_cb(const struct device *dev, const struct dronecan_transfer *request,
		      void *response, uint16_t response_size, void *user_data)
{
	struct uavcan_protocol_param_ExecuteOpcodeRequest req;
	struct storage_request r;

	ARG_UNUSED(user_data);

	CanardRxTransfer view = {
		.payload_head = request->payload,
		.payload_len = request->payload_len,
		.data_type_id = request->data_type_id,
		.transfer_id = request->transfer_id,
		.source_node_id = request->source_node_id,
	};

	if (uavcan_protocol_param_ExecuteOpcodeRequest_decode(&view, &req)) {
		return -EINVAL;
	}

	r.dev = dev;
	r.transfer = *request;
	r.transfer.payload = NULL;
	r.transfer.payload_len = 0;
	r.opcode = req.opcode;
	r.argument = req.argument;

	bool save = (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE);
	bool erase = (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE);

	if ((save || erase) &&
	    storage_accepted(dev, save ? DRONECAN_PARAM_SAVE : DRONECAN_PARAM_ERASE) &&
	    k_msgq_put(&storage_queue, &r, K_NO_WAIT) == 0) {
		return DRONECAN_SERVICE_DEFERRED;
	}

	// Not an opcode we know, refused, or too many requests waiting
	struct uavcan_protocol_param_ExecuteOpcodeResponse rsp = {.argument = req.argument};
	uint8_t buf[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
	uint32_t len = uavcan_protocol_param_ExecuteOpcodeResponse_encode(&rsp, buf);

	if (len > response_size) {
		return -ENOSPC;
	}
	memcpy(response, buf, len);
	return len;
}

int dronecan_param_register(const struct device *dev)
{
	struct dronecan_param_table *t = table_of(dev);
	int ret;

	if (t == NULL) {
		return -EINVAL;
	}
	ret = dronecan_register_service(dev, &t->getset, &getset_desc, getset_cb, NULL);
	if (ret != 0) {
		return ret;
	}
	return dronecan_register_service(dev, &t->execute, &execute_desc, execute_cb, NULL);
}

int dronecan_param_start(const struct device *dev)
{
	struct dronecan_param_table *t = table_of(dev);
	int ret;

	if (t == NULL) {
		return -EINVAL;
	}
	if (t->probed) {
		return 0;
	}
	ret = dronecan_param_init(dev);
	t->probed = (ret == 0);
	if (ret == 0) {
		ret = dronecan_param_load(dev);
		if (ret == -ENODEV) {
			LOG_WRN("%s: the settings have no storage, the parameters are not saved",
				dev->name);
			ret = 0;
		}
	}
	return ret;
}

// The key has only a checksum of the name, so the name is saved to tell parameters apart
struct stored {
	struct sensor_value value;
	char name[DRONECAN_PARAM_NAME_MAX + 1];
};

static int param_key(const struct device *dev, const char *name, char *key, size_t size)
{
	int n = snprintk(key, size, "dronecan/%s/%08x", dev->name,
			 crc32_ieee((const uint8_t *)name, strlen(name)));

	return (n > 0 && (size_t)n < size) ? 0 : -ENAMETOOLONG;
}

static bool value_is(const struct sensor_value *a, const struct sensor_value *b)
{
	return a->val1 == b->val1 && a->val2 == b->val2;
}

static int storage_ready(struct dronecan_param_table *t)
{
	if (IS_ENABLED(CONFIG_SETTINGS_NONE)) {
		return -ENODEV;
	}
	if (!t->storage) {
		int ret = settings_subsys_init();

		if (ret != 0) {
			LOG_ERR("%s: the settings did not start: %d", t->dev->name, ret);
			return -ENODEV;
		}
		t->storage = true;
	}
	return 0;
}

static int load_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg, void *param)
{
	const struct device *dev = param;
	struct stored s;
	int index;
	int ret;

	if (len != sizeof(s) || read_cb(cb_arg, &s, sizeof(s)) != sizeof(s)) {
		LOG_WRN("%s: the saved value %s is not one of ours", dev->name, key);
		return 0;
	}

	s.name[sizeof(s.name) - 1] = '\0';
	index = dronecan_param_find(dev, s.name);
	if (index < 0) {
		LOG_DBG("%s: no parameter %s any more, its saved value is ignored", dev->name,
			s.name);
		return 0;
	}

	ret = dronecan_param_write(dev, index, &s.value);
	if (ret != 0) {
		LOG_WRN("%s: the saved value of %s is not set: %d", dev->name, s.name, ret);
	}
	return 0;
}

// The storage thread and the shell can save or erase at the same time
K_MUTEX_DEFINE(storage_lock);

int dronecan_param_load(const struct device *dev)
{
	struct dronecan_param_table *t = table_of(dev);
	char subtree[SETTINGS_FULL_NAME_LEN];
	int ret;

	if (t == NULL) {
		return -EINVAL;
	}
	ret = storage_ready(t);
	if (ret != 0) {
		return ret;
	}

	snprintk(subtree, sizeof(subtree), "dronecan/%s", dev->name);
	return settings_load_subtree_direct(subtree, load_cb, (void *)dev);
}

static int param_save(const struct device *dev)
{
	struct dronecan_param_table *t = table_of(dev);
	int result;
	int ret;

	if (t == NULL) {
		return -EINVAL;
	}
	result = storage_ready(t);
	if (result != 0) {
		return result;
	}

	for (uint16_t i = 0; i < dronecan_param_count(dev); i++) {
		struct sensor_value def, cur;
		const struct dronecan_param *p = dronecan_param_get(dev, i, &def);
		char key[SETTINGS_FULL_NAME_LEN];
		struct stored s;

		if (p->read_only || param_key(dev, p->name, key, sizeof(key)) != 0) {
			continue;
		}
		ret = dronecan_param_read(dev, i, &cur);
		if (ret == 0 && value_is(&cur, &def)) {
			// Back at its default: nothing to keep
			ret = settings_delete(key);
		} else if (ret == 0) {
			memset(&s, 0, sizeof(s));
			s.value = cur;
			strncpy(s.name, p->name, sizeof(s.name) - 1);
			ret = settings_save_one(key, &s, sizeof(s));
		}
		if (ret != 0) {
			LOG_ERR("%s: %s is not saved: %d", dev->name, p->name, ret);
			result = (result == 0) ? ret : result;
		}
	}
	return result;
}

struct erase {
	const char *subtree;
	int result;
};

// Also deletes what was saved for parameters that are not present in this firmware
static int erase_cb(const char *key, size_t len, settings_read_cb read_cb, void *cb_arg,
		    void *param)
{
	struct erase *e = param;
	char name[SETTINGS_FULL_NAME_LEN];
	int ret;

	snprintk(name, sizeof(name), "%s/%s", e->subtree, key);
	ret = settings_delete(name);
	if (ret != 0) {
		LOG_ERR("%s is not erased: %d", name, ret);
		e->result = (e->result == 0) ? ret : e->result;
	}
	return 0;
}

static int param_erase(const struct device *dev)
{
	struct dronecan_param_table *t = table_of(dev);
	char subtree[SETTINGS_FULL_NAME_LEN];
	struct erase e = {.subtree = subtree};
	int ret;

	if (t == NULL) {
		return -EINVAL;
	}
	ret = storage_ready(t);
	if (ret != 0) {
		return ret;
	}

	snprintk(subtree, sizeof(subtree), "dronecan/%s", dev->name);
	ret = settings_load_subtree_direct(subtree, erase_cb, &e);
	if (ret != 0) {
		return ret;
	}

	// The running node goes back to the defaults as well
	for (uint16_t i = 0; i < dronecan_param_count(dev); i++) {
		struct sensor_value def;
		const struct dronecan_param *p = dronecan_param_get(dev, i, &def);

		if (p->read_only) {
			continue;
		}
		ret = dronecan_param_write(dev, i, &def);
		if (ret != 0) {
			LOG_WRN("%s: %s is not set to its default: %d", dev->name, p->name, ret);
		}
	}
	return e.result;
}

int dronecan_param_save(const struct device *dev)
{
	int ret;

	k_mutex_lock(&storage_lock, K_FOREVER);
	ret = param_save(dev);
	k_mutex_unlock(&storage_lock);
	return ret;
}

int dronecan_param_erase(const struct device *dev)
{
	int ret;

	k_mutex_lock(&storage_lock, K_FOREVER);
	ret = param_erase(dev);
	k_mutex_unlock(&storage_lock);
	return ret;
}
