/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// The sensors with a driver the module knows.
//
// A zephyr,dronecan-sensor node that lists no channels gets the parameters of this table, picked
// by the compatible of the sensor it points at. A node that lists its channels does not use the
// table, so a sensor that is not here only needs its channels in the devicetree.
//
// To add a driver:
//  1. Read its attr_get and attr_set: which channels and attributes does it answer for?
//  2. Define PARAM_KNOWN_<compatible>(child, X), with the compatible spelled as the devicetree
//     macros do (invensense,icm4268x is invensense_icm4268x). It calls
//     X(child, CHANNEL, "channel", ATTRIBUTE, "attribute") once for each one: the names after
//     SENSOR_CHAN_ and SENSOR_ATTR_, and the lowercase names of the binding for the strings.
//  3. Add the compatible to PARAM_KNOWN_COMPATS.
// List only what the driver answers for. Each one is read once at start, and a failure is a
// warning.
//
// An application can add a driver without changing the module. It provides a
// dronecan_param_known_extra.h in an include path that defines PARAM_KNOWN_EXTRA(F, ...) as
// F(<compatible>, __VA_ARGS__) for each driver, and the PARAM_KNOWN_<compatible>(child, X) of each.

#ifndef ZEPHYR_MODULES_DRONECAN_DRONECAN_PARAM_KNOWN_H_
#define ZEPHYR_MODULES_DRONECAN_DRONECAN_PARAM_KNOWN_H_

#if __has_include("dronecan_param_known_extra.h")
#include "dronecan_param_known_extra.h"
#else
#define PARAM_KNOWN_EXTRA(F, ...)
#endif

// TDK ICM-42688 family, and the IIM-42653 that uses the same driver
#define PARAM_KNOWN_invensense_icm4268x(child, X)                                                  \
	X(child, ACCEL_XYZ, "accel_xyz", SAMPLING_FREQUENCY, "sampling_frequency")                 \
	X(child, ACCEL_XYZ, "accel_xyz", FULL_SCALE, "full_scale")                                 \
	X(child, GYRO_XYZ, "gyro_xyz", SAMPLING_FREQUENCY, "sampling_frequency")                   \
	X(child, GYRO_XYZ, "gyro_xyz", FULL_SCALE, "full_scale")

// AKM AK09940A magnetometer: the sampling frequency
#define PARAM_KNOWN_asahi_kasei_ak09940a(child, X)                                                 \
	X(child, MAGN_XYZ, "magn_xyz", SAMPLING_FREQUENCY, "sampling_frequency")

// F is called as F(compatible, ...) for each of the compatibles
#define PARAM_KNOWN_COMPATS(F, ...)                                                                \
	F(invensense_icm4268x, __VA_ARGS__)                                                        \
	F(asahi_kasei_ak09940a, __VA_ARGS__)                                                       \
	PARAM_KNOWN_EXTRA(F, __VA_ARGS__)

#endif // ZEPHYR_MODULES_DRONECAN_DRONECAN_PARAM_KNOWN_H_
