/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT zephyr_dronecan

#include <string.h>

#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include "dronecan_param.h"
#include "dronecan_param_known.h"

LOG_MODULE_DECLARE(dronecan, CONFIG_DRONECAN_LOG_LEVEL);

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

	return (t == NULL) ? 0 : t->num_active;
}

const struct dronecan_param *dronecan_param_get(const struct device *dev, uint16_t index,
						struct sensor_value *def)
{
	struct dronecan_param_table *t = table_of(dev);

	if (t == NULL || index >= t->num_active) {
		return NULL;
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

	return -ENOENT;
}

int dronecan_param_read(const struct device *dev, uint16_t index, struct sensor_value *val)
{
	struct dronecan_param_table *t = table_of(dev);
	const struct dronecan_param *p;

	if (t == NULL || index >= t->num_active || val == NULL) {
		return -EINVAL;
	}

	p = &t->params[t->active[index]];
	if (p->sensor != NULL) {
		return sensor_attr_get(p->sensor, p->chan, p->attr, val);
	}

	*val = t->state[t->active[index]].value;
	return 0;
}
