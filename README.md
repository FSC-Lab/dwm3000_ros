# DWM3000 ROS

UWB inter-vehicle ranging for cooperatively localizing quadrotors. Each vehicle
carries one or more ESP32 + DWM3000 modules. A ROS 2 node commands the modules
to measure the distance to the modules of other vehicles and publishes the
ranges for the [colosys](https://github.com/Hs293Go/colosys) estimator.

This software started as the ranging system of the flight tests in **Observability-Aware
Control for Cooperatively Localizing Quadrotor UAVs**.

| Directory             | Content                                                           |
| --------------------- | ----------------------------------------------------------------- |
| `dwm3000_ros/`        | ROS 2 driver node, and a software module for tests without hardware |
| `dwm3000_msgs/`       | ROS 2 message with the details of one ranging exchange            |
| `firmware/uwb-twr/`   | Rust library: two-way ranging and the serial protocol (`no_std`)  |
| `firmware/uwb-node/`  | Rust firmware of the ESP32 + DWM3000 module                       |
| `protocol/`           | Test frames that the driver and the firmware must agree on        |
| `hardware/`           | OpenSCAD model of a bracket that holds a module in a vertical plane |
| `docs/`               | Hardware, serial protocol, first tests on hardware, range characterization |

## How it works

- A module listens on the radio and answers the polls of other modules.
- The driver node sends a range request to one of its modules. The module does
  one two-way ranging exchange with one module of a peer vehicle and sends a
  report. Only one exchange is in progress at a time, thus two modules of one
  vehicle do not transmit at the same time.
- The node goes through all pairs (own module, peer module) at `rate` exchanges
  each second. One exchange with its report is approximately 20 ms at
  115200 baud. The node does not send a request while it waits for a report,
  thus a `rate` that is too high gives fewer ranges, not more.
- The node publishes a range only if its frame has a correct CRC, its report has
  the status OK and its values are possible. A range that fails is counted in
  the diagnostics and not published.

## Driver node

### Dependencies

- ROS 2 Humble on Ubuntu 22.04 (JetPack 6 or a desktop computer), or ROS 2
  Jazzy on Ubuntu 24.04.
- `colosys_msgs` in the same workspace.
- `diagnostic_updater` (`ros-humble-diagnostic-updater`).

### Build and test

Put this repository and `colosys_msgs` in the `src` directory of a colcon
workspace. Then:

```sh
source /opt/ros/humble/setup.bash
colcon build --packages-up-to dwm3000_ros
colcon test --packages-select dwm3000_ros
colcon test-result --verbose
```

### Run

```sh
ros2 launch dwm3000_ros dwm3000.launch.xml namespace:=px4_1 \
  params_file:=/path/to/leader.yaml
```

`config/leader.yaml` is the vehicle that starts the exchanges. `config/follower.yaml`
is a vehicle that only answers; its node only monitors its modules.
`config/single_pair.yaml` is for one module on each side; `docs/flight_test.md`
gives the procedure to record ranges with it.
`config/follower_initiator.yaml` (one tag on each vehicle) and
`config/follower_initiator_two_tags.yaml` are for a driver on the follower computer;
`docs/shadow_flight.md` gives the procedure to record the inputs of the
estimator with it.

### Topics

| Topic              | Type                             | Content                                         |
| ------------------ | -------------------------------- | ----------------------------------------------- |
| `uwb/range`        | `colosys_msgs/msg/Range`         | One range between two tags (reliable, depth 100) |
| `uwb/range_detail` | `dwm3000_msgs/msg/RangeDetail`   | The same range with intervals, clock offset and receive power |
| `/diagnostics`     | `diagnostic_msgs/DiagnosticArray` | State and counters of each serial port          |

### Parameters

| Parameter               | Default            | Meaning                                                          |
| ----------------------- | ------------------ | ---------------------------------------------------------------- |
| `vehicle_id`            | `0`                | Identifier of this vehicle                                       |
| `ports`                 | `["/dev/ttyUSB0"]` | Serial ports of the modules of this vehicle                      |
| `baud`                  | `115200`           | Baud rate; the firmware uses 115200                              |
| `peer_ids`              | none               | Vehicles to range to. Without a value the node only monitors     |
| `rate`                  | `20.0`             | Exchanges each second, for all pairs together                    |
| `double_sided`          | `true`             | Double-sided two-way ranging; `false` is single-sided            |
| `range_variance`        | `0.0`              | Value of `variance` in `uwb/range` [m^2]; 0 is "not known"       |
| `publish_as_peer`       | `false`            | Publish each range on `uwb/range` as the measurement of the peer vehicle |
| `min_range`             | `-2.0`             | A reported range below this value is not published [m]           |
| `max_range`             | `200.0`            | A reported range above this value is not published [m]           |
| `request_timeout`       | `0.09`             | Time to wait for the report of a request before the next request [s] |
| `report_period`         | `5.0`              | Time between two summaries of each link in the log; 0 gives no summary [s] |
| `modules.addresses`     | none               | Address of each module of the team (`UWB_ADDRESS` of its firmware) |
| `modules.vehicle_ids`   | none               | Vehicle of each module                                           |
| `modules.tag_indices`   | none               | Tag index of each module on its vehicle                          |
| `modules.range_offsets` | all 0              | Distance that the node subtracts for each module [m]             |

The `modules.*` lists have one entry for each module and the same length. The
node learns which module is on which port from the status frames of the
modules; the order of `ports` is not important.

The published range is the reported range minus the offsets of the two modules.
Use the offsets for the calibration of the antenna delays. The node applies no
other correction and does not reject outliers.

### Time of a range

A module gives each range the time of its own clock. The node estimates the
offset between the module clock and the ROS clock from the arrival of all
frames, and publishes the measurement time in the ROS clock. Before the
estimate has 20 frames, and if a result is not possible, the node uses the
arrival time of the report. `device_time` in `uwb/range_detail` shows which
time a range has.

The smallest delay of the serial link stays in the measurement time as an
error. With a USB serial adapter, set its latency timer to 1 ms.

### Tests without hardware

`fake_dwm3000` is a software module on a pseudo-terminal. It speaks the serial
protocol of the firmware.

```sh
ros2 run dwm3000_ros fake_dwm3000 --link /tmp/uwb0 --address 0x10 --range 4.2 \
  --sigma 0.03 --fail 0.1 --corrupt 0.1
```

Then put `/tmp/uwb0` in the `ports` parameter of the node.

## Firmware

The firmware is written in Rust for the Makerfabs ESP32 UWB DW3000 board
(`docs/hardware.md`).

### Tools

```sh
cargo install espup espflash   # espflash 4.7 needs Rust 1.95 or newer
espup install --targets esp32
. ~/export-esp.sh
```

### Tests on the host

`uwb-twr` has no dependency on the hardware. Its tests do the ranging between
two simulated modules with different clocks.

```sh
cd firmware/uwb-twr && cargo test
```

### Build and flash

Each module needs its own address. The address is a build setting:

```sh
cd firmware/uwb-node
UWB_ADDRESS=0x10 cargo run --release
```

`UWB_ANTENNA_DELAY` sets the antenna delay of the module (default 16385).

The lights of the module show its address. The number of flashes in a group
is the first hexadecimal digit of the address: 1 flash for `0x10` and `0x11`,
2 flashes for `0x20` and `0x21`. A pause of 1 s follows each group.

## Development

`pre-commit install` adds the format and lint checks of
`.pre-commit-config.yaml` to `git commit`.
