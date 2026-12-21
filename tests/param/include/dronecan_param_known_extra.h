/*
 * Copyright (c) 2026 3DR, Inc.
 * SPDX-License-Identifier: Apache-2.0
 */

// Makes the test sensor a sensor the module knows, with the attributes of an imu

#ifndef DRONECAN_PARAM_KNOWN_EXTRA_H_
#define DRONECAN_PARAM_KNOWN_EXTRA_H_

#define PARAM_KNOWN_EXTRA(F, ...) F(vnd_dronecan_test_sensor, __VA_ARGS__)

#define PARAM_KNOWN_vnd_dronecan_test_sensor(child, X)                                             \
	X(child, ACCEL_XYZ, "accel_xyz", SAMPLING_FREQUENCY, "sampling_frequency")                 \
	X(child, ACCEL_XYZ, "accel_xyz", FULL_SCALE, "full_scale")                                 \
	X(child, GYRO_XYZ, "gyro_xyz", SAMPLING_FREQUENCY, "sampling_frequency")                   \
	X(child, GYRO_XYZ, "gyro_xyz", FULL_SCALE, "full_scale")

#endif // DRONECAN_PARAM_KNOWN_EXTRA_H_
