# DroneCAN Protocol Stack for Zephyr RTOS

A [DroneCAN](https://dronecan.github.io/) (UAVCAN v0) protocol stack for [Zephyr RTOS](https://zephyrproject.org/).

Built on [libcanard](https://github.com/dronecan/libcanard/), with devicetree-configured, multi-instanced nodes that sit on top of Zephyr's CAN controller API.

> **Status:** early development. APIs may change before the first tagged release.

## Features

- Devicetree-configured nodes: node ID, bitrate and memory pool come from the overlay
- Multiple instances (for example, one node per CAN bus)
- NodeStatus broadcast and node discovery table
- Dynamic Node ID Allocation (DNIA): server and client
- Callback-based message and service subscription
- Kconfig-selectable message set (so unused DSDL code is not built)
- Optional shell commands (`CONFIG_DRONECAN_SHELL`): list nodes, show stats, monitor and subscribe to messages, publish test messages
- GetNodeInfo service (`CONFIG_DRONECAN_SERVICE_GET_NODE_INFO`)
- RestartNode service (`CONFIG_DRONECAN_SERVICE_RESTART_NODE`)
- Parameters (`CONFIG_DRONECAN_SERVICE_PARAM`): the node answers GetSet with the attributes of its sensors, parameters declared in the devicetree and the stack it runs
- Saved parameters: Store All and Erase All keep them in the settings, so they survive a reset
- Shell commands for the parameters (`CONFIG_DRONECAN_SHELL_PARAM`): list, read, set, save and erase them
- *Planned:* firmware update
- *Planned:* shell commands that decode and print message fields, and publish messages from field values (today they take message names and raw hex bytes)

## Requirements

- Zephyr (version/fork: *TBD*)
- A board with a Zephyr CAN controller driver and a CAN transceiver
- Python 3 and the packages in [`requirements.txt`](requirements.txt) (for DSDL code generation at build time)

## Being tested on

- 3DR Control N1 (STM32H743)
- 3DR KitCAN (STM32F303)

## Getting started

### Add the module to your west manifest

libcanard is included as a git submodule, so the project entry must set `submodules: true`:

```yaml
manifest:
  projects:
    - name: zephyr-dronecan
      url: <repo url>
      revision: main
      path: modules/lib/zephyr-dronecan
      submodules: true
```

The DSDL definitions and the DSDL code generator (`dronecan_dsdlc`) are west projects. Your manifest
must provide them too, either by importing this repository's [`west.yml`](west.yml) or by listing
`DSDL` and `dronecan_dsdlc` itself with the revisions pinned there.

Then run `west update`. If you clone the repository directly, use `git clone --recursive`
(or `git submodule update --init` afterwards).

### Install the Python dependencies

The module declares [`requirements.txt`](requirements.txt) for `west packages`, so this installs
them together with Zephyr's own requirements:

```sh
west packages pip --install
```

or install only this module's packages with `pip install -r requirements.txt`.

## Configuration

### Devicetree

A DroneCAN node is described in devicetree and attached to a CAN controller. The binding is
[`dts/bindings/zephyr,dronecan.yaml`](dts/bindings/zephyr,dronecan.yaml) and may change while the
`zephyr` vendor prefix is pending approval:

```dts
dronecan0: dronecan {
	compatible = "zephyr,dronecan";
	can-buses = <&fdcan1>;
	node-id = <42>;
	mem-blocks = <64>;
	status = "okay";
};
```

| Property | Description |
| --- | --- |
| `can-buses` | CAN controller used by the node. One controller is supported for now. |
| `node-id` | Static node ID (1-127), or 0 for an anonymous node. |
| `mem-blocks` | libcanard memory pool size in blocks (default 64). |

The bus speed is not a property of the DroneCAN node. It is set on the CAN controller with the
standard `bitrate` property, and DroneCAN normally uses 1 Mbit/s.

#### 3DR Control N1

The board already enables `fdcan1` (pins and clocks are set in the board devicetree). Set the
bitrate in your overlay and add the node:

```dts
&fdcan1 {
	bitrate = <1000000>;
};

/ {
	dronecan0: dronecan {
		compatible = "zephyr,dronecan";
		can-buses = <&fdcan1>;
		node-id = <42>;
		status = "okay";
	};
};
```

Then enable the module in `prj.conf`:

```ini
CONFIG_CAN=y
CONFIG_DRONECAN=y
```

### Messages

Every broadcast message type is a Kconfig option (`CONFIG_DRONECAN_MSG_<NAMESPACE>_<NAME>`), and
only the enabled ones are built. NodeStatus is always on, and the DNIA options select the
allocation message. After the DSDL revision changes, regenerate the options and the message
table, then commit the result:

```sh
python3 scripts/gen_kconfig_messages.py <DSDL directory>
```

With `--check` nothing is written, and the script fails if the committed files differ from what the
DSDL gives. CI runs it on the DSDL revision pinned in `west.yml`.

### Services

A node answers a DroneCAN service request with a handler you register. The handler fills the
response and returns its length, and the module sends it to the requester with the request's
transfer ID and priority. There is one handler per service ID (0 to 255).

```c
static int echo(const struct device *dev, const struct dronecan_transfer *req,
		void *response, uint16_t response_size, void *user_data)
{
	if (req->payload_len > response_size) {
		return -ENOSPC;	// a negative errno sends no response
	}
	memcpy(response, req->payload, req->payload_len);
	return req->payload_len;
}

static struct dronecan_service svc;
static const struct dronecan_msg_desc desc = {
	.id = MY_SERVICE_ID,
	.signature = MY_SERVICE_SIGNATURE,
};

dronecan_register_service(dev, &svc, &desc, echo, NULL);
```

For a service from the DSDL, use its generated `*_ID` and `*_SIGNATURE` macros. The generated
encoders write up to the type's `MAX_SIZE` bytes, so encode into a buffer of that size and copy the
result into `response`. The response buffer holds `CONFIG_DRONECAN_MAX_SERVICE_RESPONSE` bytes (256
by default). `dronecan_get_stats()` counts requests, responses and failures.

Handlers and subscription callbacks run in the receive thread with no lock held:

- Keep them short. They delay all reception of the node, and the receive queue
  (`DRONECAN_RX_MSGQ_SIZE` frames) can overflow. Hand slow work, such as a flash write, to another
  thread.

- They may call `dronecan_broadcast()`, but not `dronecan_stop()` or the unsubscribe and
  unregister calls: those wait for a running callback, so they would wait for themselves.

- The request or message payload is valid only during the call. Keep `*sub` or `*svc` valid until
  the unsubscribe or unregister call returns.

### GetNodeInfo

With `CONFIG_DRONECAN_SERVICE_GET_NODE_INFO=y` the node answers GetNodeInfo, which tools such as the
DroneCAN GUI Tool use to name and identify a node. A node that gets its ID from an allocator must
have it. The answer is built from:

| Field | Comes from |
| --- | --- |
| Name | `CONFIG_DRONECAN_NODE_NAME`: a reversed domain name such as `com.vendor.product`, with `a-z`, `0-9`, `.`, `-` and `_`, at most 80 characters (default `org.zephyrproject.dronecan`) |
| Software version | `git describe` of the application directory: the latest tag `[v]MAJOR.MINOR...` and the first 8 digits of the commit. With no tag it is 0.0, so tag a release, for example `v0.1.0`. `-DDRONECAN_VERSION_GIT_DIR=<dir>` picks another directory |
| Hardware version | `CONFIG_DRONECAN_HW_PID` (16 bits), or when it is 0 the product ID of the USB device in the build (`CDC_ACM_SERIAL_PID`). The high byte is the major version and the low byte the minor one, so `0x1186` is 17.134. A build without USB must set it |
| Unique ID | The MCU serial number, padded with zeros. It is the same ID the node uses to ask for a node ID |
| Status | The current health, mode, vendor status and uptime |

### RestartNode

With `CONFIG_DRONECAN_SERVICE_RESTART_NODE=y` the node answers RestartNode, the request behind the
Restart button of the DroneCAN GUI Tool. A wrong magic number or a short request gets `ok = false`.

With the right number, the node asks the callback set with `dronecan_set_restart_handler()`: 0
accepts, a negative error code refuses (for example while armed), and no callback always accepts.
A refusal gets `ok = false`. An acceptance gets `ok = true`, and the node resets the MCU
`CONFIG_DRONECAN_RESTART_DELAY_MS` later (500 ms by default), so the answer leaves the bus first.
An accepted restart is final: `dronecan_stop()` does not cancel it.

The reset is `sys_reboot(SYS_REBOOT_COLD)`. A board or a test can replace it by defining the weak
function `dronecan_restart_now()`.

### Parameters

With `CONFIG_DRONECAN_SERVICE_PARAM=y` (it needs `CONFIG_SENSOR=y`) the node answers GetSet, the
request behind the Fetch All button of the DroneCAN GUI Tool and behind changing a value in its
table. The parameters come from the children of the `zephyr,dronecan` node, so the table is built
at build time from the devicetree of the application.

A `zephyr,dronecan-sensor` child exposes a sensor. Its attributes, such as the sampling frequency,
become parameters named `<child name>.<channel>.<attribute>`:

```dts
&dronecan0 {
	imu1 {
		compatible = "zephyr,dronecan-sensor";
		sensor = <&imu1>;
	};

	imu2 {
		compatible = "zephyr,dronecan-sensor";
		sensor = <&imu2>;
		channels = "accel_xyz", "gyro_xyz";
		attributes = "sampling_frequency", "full_scale";
	};
};
```

- Without `channels`, the channels and attributes are those of the driver of the sensor, if the
  module knows it (see below). `imu1` gets `imu1.accel_xyz.sampling_frequency`,
  `imu1.accel_xyz.full_scale`, `imu1.gyro_xyz.sampling_frequency` and `imu1.gyro_xyz.full_scale`.
- A sensor the module does not know needs `channels`. Without `attributes` all seven are tried
  (`sampling_frequency`, `oversampling`, `full_scale`, `offset`, `lower_thresh`, `upper_thresh` and
  `hysteresis`). Some drivers print an error for every attribute they do not have, so list the
  ones the driver has.
- The first start of the node reads each attribute and keeps the ones the driver answers for. The
  default shown is the value the driver had then. A sensor that is not ready at that moment has no
  parameters until the next reset.

A `zephyr,dronecan-param` child is a parameter of the application:

```dts
	led_brightness {
		compatible = "zephyr,dronecan-param";
		param-name = "LED_BRIGHTNESS";
		type = "integer";		// integer, real or boolean
		default-value = <100 0>;	// <val1 val2>, val2 in millionths: <1 500000> is 1.5
		min-value = <0 0>;		// optional
		max-value = <100 0>;		// optional
	};
```

The parameters are listed in the order of the devicetree, and `DRONECAN_STACK` comes last. It is a
read-only string every node has: `zephyr-dronecan`, the version of the module from `git describe`,
and the version of Zephyr. A name of more than 92 characters, two parameters with the same
`param-name`, a limit that excludes the default, and a sensor that needs `channels` stop the build.

GetSet finds a parameter by name, or by index when the request has no name, and an unknown name or
index gets an empty answer, which is how a client finds the end of the list. A request with a value
sets the parameter and the answer has the value it ended up with: a sensor attribute is set in the
driver, which may round it or refuse it, and a parameter of the application has to be within its
limits. A value of another type, and any value for `DRONECAN_STACK`, leaves the parameter as it is.
An integer is accepted for a real parameter.

Values use the units of the Zephyr sensor API, not those of the DroneCAN messages, which the node
converts when it encodes them:

| Attribute | Unit |
|---|---|
| accelerometer | m/s² (`313.8` is 32 g) |
| gyroscope | rad/s (`69.8` is 4000 °/s) |
| magnetometer | gauss |
| sampling frequency | Hz |
| pressure, temperature | kPa, °C |

The module knows the ICM-42688 family and the IIM-42653 (`invensense,icm4268x`: sampling frequency
and full scale of the accelerometer and the gyroscope) and the AK09940A
(`asahi-kasei,ak09940a`: sampling frequency). To add a driver, see `src/dronecan_param_known.h`.

The application reads a parameter by name with `dronecan_get_param_int()`,
`dronecan_get_param_real()` or `dronecan_get_param_bool()`, once the node has started. They return
-ENOENT for an unknown name and -EINVAL for a parameter of another type.

#### Saving

Store All of the GUI Tool saves the parameters that differ from their default in the Zephyr
settings, and the node applies them when it first starts. Erase All deletes them and sets the
defaults at once. The application chooses the settings backend, for example ZMS in a
`storage_partition`, and without one the node answers `ok = false`. See
`samples/dronecan_peripheral/boards/control_n1.overlay` for an example.

The application can refuse a save or an erase, for example while armed, with
`dronecan_set_param_handler()`. The handler runs in the receive thread: 0 accepts, and a negative
errno makes the node answer `ok = false`. Without a handler the node always accepts.

### Shell

With `CONFIG_SHELL=y` and `CONFIG_DRONECAN_SHELL=y` the `dc` command is available. `<dev>` is the
devicetree device name and `<msg>` the full DSDL name of an enabled message.

| Command | Description |
| --- | --- |
| `dc list` | DroneCAN devices |
| `dc msgs` | Enabled messages |
| `dc status <dev>` | Node ID, counters, memory pool use and CAN controller state and error counters |
| `dc nodes <dev>` | Nodes seen on the bus (needs `CONFIG_DRONECAN_NODE_TABLE`) |
| `dc param list <dev>` | The parameters and their values (needs `CONFIG_DRONECAN_SERVICE_PARAM`) |
| `dc param get <dev> <name>` | The value of one parameter |
| `dc param set <dev> <name> <value>` | Set a parameter and print the value it ended up with, it is not saved |
| `dc param save <dev>` | Save the parameters that differ from their default |
| `dc param erase <dev>` | Erase the saved parameters and set the defaults |
| `dc subscribe <dev> <msg>` | Print each received message as hex bytes |
| `dc unsubscribe <dev> <msg>` | Stop printing it |
| `dc monitor <dev> on\|off\|show` | Count the messages of every enabled type |
| `dc peripheral <dev> [timeout s]` | Ask an allocator for a node ID (the node needs `node-id = <0>`; needs `CONFIG_DRONECAN_DNIA_CLIENT`) |
| `dc publish <dev> <msg> <hex> [-r <hz>]` | Broadcast raw bytes, once or repeated at a rate |
| `dc unpublish <dev> <msg>` | Stop a repeated message |

Until the node has started, `dc param list` shows only `DRONECAN_STACK`. Values use Zephyr units,
and `set` prints the value the driver kept. `save` and `erase` work as Store All and Erase All, and
the handler of the application is not asked.

```
uart:~$ dc param set dronecan imu1.accel_xyz.sampling_frequency 200
imu1.accel_xyz.sampling_frequency = 200
uart:~$ dc param save dronecan
parameters saved
```

## Samples

### `samples/dronecan`

A minimal application that declares a DroneCAN node in devicetree and calls the public API. It has
overlays for `native_sim` (the node sits on the CAN loopback controller) and for the 3DR Control N1.

```sh
west build -b native_sim samples/dronecan
west build -b control_n1 samples/dronecan
```

### `samples/dronecan_shell`

Starts a node and leaves the `dc` shell commands to drive it. On the 3DR Control N1 the shell runs
on a USB CDC ACM port and the console is turned off, so a USB cable is enough. On `native_sim` the
node sits on the CAN loopback controller. To try `dc peripheral`, set `node-id = <0>` in the
overlay and connect an allocator.

```sh
west build -b native_sim samples/dronecan_shell
west build -b control_n1 samples/dronecan_shell
```

### `samples/dronecan_peripheral`

An anonymous node (node ID 0) that asks an allocator on the bus for its node ID with
`dronecan_dnia_request()`, then reports its statistics. On the 3DR Control N1 the allocator is a
flight controller or the DroneCAN GUI Tool, or another board running `samples/dronecan` (it enables
the allocation server). On `native_sim` a second node plays the allocator.

It also answers GetNodeInfo, as `org.zephyrproject.periph` on `native_sim` and as
`com.3dr.cn1-periph` on the Control N1, so the node shows up by name in the DroneCAN GUI Tool.
It answers RestartNode too.

It also answers GetSet. On the Control N1 the parameters are the IMUs and the magnetometer, and on
both boards there are three of the application (`DEMO_INT`, `DEMO_REAL` and `DEMO_BOOL`) to try in
the DroneCAN GUI Tool: Fetch All lists them, and a value inside the limits can be changed. Store
All saves what differs from the defaults and a reset keeps it, and Erase All brings the defaults
back.

```sh
west build -b native_sim samples/dronecan_peripheral
west build -b control_n1 samples/dronecan_peripheral
```

### `samples/dronecan_sensor`

A peripheral without sensors: it gets its node ID from an allocator like `samples/dronecan_peripheral`
and then sends made-up readings. `BatteryInfo` (a discharging 4S battery, 1 Hz),
`RawAirData` (sea level with a varying dynamic pressure, 20 Hz) and a lidar `Measurement` (0.5 to 3.5 m,
10 Hz). A flight controller or the DroneCAN GUI Tool should show them as live data. On `native_sim` a second
node plays the flight controller and counts what arrives.

It also answers GetNodeInfo, as `org.zephyrproject.sensor` on `native_sim` and as
`com.3dr.cn1-sensor` on the Control N1.

```sh
west build -b native_sim samples/dronecan_sensor
west build -b control_n1 samples/dronecan_sensor
```

If the DSDL projects are not in the default location, point CMake at them with
`-DDRONECAN_DSDL_DIR=<path>` and `-DDRONECAN_DSDLC_DIR=<path>`.

## Tests

The tests are [ztest](https://docs.zephyrproject.org/latest/develop/test/ztest.html) suites that
run on `native_sim`, with the nodes on the CAN loopback controller:

```sh
west twister -T tests -p native_sim
```

| Suite | Covers |
| --- | --- |
| `tests/core` | Start and stop, publishing, subscriptions, multi-frame delivery, NodeStatus and the node table, statistics |
| `tests/dnia` | The allocation server and the allocation client |
| `tests/node_info` | GetNodeInfo, asked by a separate libcanard client: name, versions, unique ID, status and uptime |
| `tests/restart` | RestartNode, asked by a separate libcanard client: accept, refuse, wrong magic number, short request, repeated requests, stop |
| `tests/services` | The service registry: registration, single and multi-frame requests, handler errors, requests for other nodes, unregister, priorities |
| `tests/param` | The parameter table (known and listed channels, probing, limits, names, `DRONECAN_STACK`) and GetSet, asked by a separate libcanard client: by name and index, the end of the list, setting, limits and types; saving them, and ExecuteOpcode |
| `tests/messages` | The message table and `Kconfig.messages` against the headers dronecan_dsdlc generates, for all messages |

Only one node on a bus should be an allocator. The allocation server option applies to the whole
image, so every node with an ID in the `tests/dnia` image answers requests: the suite keeps a single
node with an ID.

## How it works

Each node has its own libcanard instance, memory pool, queues and three threads: receive
(`dronecan_rx`), transmit (`dronecan_tx`, a work queue) and housekeeping (`dronecan_hk`, NodeStatus
and expiry). Several nodes can share a CAN controller: the first one started owns it.

- **Locks:** `lifecycle_mtx` → `canard_mtx` → `table_mtx`, and `canard_mtx` → `sub_mtx`. Never call
  a callback while holding `canard_mtx` or `sub_mtx`, and never log or call `can_send()` while
  holding `canard_mtx`. libcanard runs its accept and reception callbacks with `canard_mtx` held.

- **Receiving:** the receive thread feeds frames to libcanard and copies each wanted transfer
  (up to `DRONECAN_MAX_RX_PAYLOAD` bytes) while still under the lock. It calls subscribers and
  service handlers only after releasing it. Only broadcasts reach the module's own handlers,
  because a service can have the same number as a message.

- **Sending:** frames go out one at a time with a completion callback, so frames with the same ID
  keep their order. A frame nobody acknowledges within `DRONECAN_TX_ACK_TIMEOUT_MS` makes the node
  drop its queued frames, counted in `tx_err`, until the bus answers again.

- **Memory:** the pool is `mem-blocks` blocks, aligned to 8. libcanard keeps one block per
  accepted (message type, source node) pair until it goes stale, so a dense bus can need more than
  the default 64. `dronecan_get_stats()` reports the peak.

- **Time:** libcanard treats a timestamp of 0 as unset, so the module passes uptime in
  microseconds plus one.

- **Allocation:** only one node on a bus should be an allocator: the option applies to the whole
  image, so every node with an ID answers requests.

## Repository layout

## Compatibility

- Interoperability target: ArduPilot AP\_Periph and PX4 DroneCAN peripherals, DroneCAN GUI Tool
- Devicetree compatible: `zephyr,dronecan`. This module aims to be vendor neutral, so it uses the `zephyr` vendor prefix. That is a proposal for upstream and is pending approval by the Zephyr maintainers, so it may change.
- Zephyr version support is *TBD*

## Contributing

Contributions are welcome. Please follow Zephyr's coding style, add tests, and sign off your commits (`git commit -s`) under the [Developer Certificate of Origin](https://developercertificate.org/).

## License

Apache-2.0. See [LICENSE](LICENSE).

Third-party components keep their own licenses:
- libcanard: MIT
- DroneCAN DSDL definitions: MIT
- dronecan_dsdlc (build-time generator, not distributed): (L)GPL v3; generated code is MIT

A firmware that includes these components must keep their copyright and permission notices: see
[THIRD_PARTY_LICENSES.md](THIRD_PARTY_LICENSES.md).
