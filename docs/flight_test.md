# Range recording with one module on each side

This procedure records ranges between one module on a ground computer and one
module on a vehicle. The module on the vehicle needs only 5 V power: it answers
the polls of the ground module without a host computer.

Do the checks of `docs/bringup.md` on a table before the first flight. The
firmware has not run on hardware before.

## Before the test

1. Flash the two modules with different addresses (`README.md`, "Build and
   flash"):

   ```sh
   cd firmware/uwb-node
   UWB_ADDRESS=0x10 cargo run --release   # the ground module
   UWB_ADDRESS=0x20 cargo run --release   # the vehicle module
   ```

   To flash on a computer that has `espflash` but not the Rust toolchain for
   the ESP32, copy the file `target/xtensa-esp32-none-elf/release/uwb-node` of
   each build and use `espflash flash --chip esp32 <file>`.
2. Write the address on each module.
3. Build the workspace on the ground computer (`README.md`, "Build and test").

## Table check

1. Connect the ground module to the ground computer and supply the vehicle
   module with power. Put them 1 m to 3 m apart.
2. Start the driver. `config/single_pair.yaml` is for module 0x10 on the ground
   computer and module 0x20 on the vehicle:

   ```sh
   ros2 launch dwm3000_ros dwm3000.launch.xml \
     params_file:=$(ros2 pkg prefix dwm3000_ros)/share/dwm3000_ros/config/single_pair.yaml
   ```

   Change `ports` in a copy of the file if the module is not `/dev/ttyUSB0`.
3. In a second terminal, look at the state and the counters of the module:

   ```sh
   ros2 topic echo /diagnostics --once
   ros2 topic hz /uwb/range
   ros2 topic echo /uwb/range --field range
   ```

   The rate must be near 20 Hz. The table below gives the cause of each
   problem.

| Diagnostics                                   | Cause                                                             |
| --------------------------------------------- | ----------------------------------------------------------------- |
| "the serial port is down"                     | Incorrect port, no permission (group `dialout`), or a second program has the port |
| "no status frame from the module"             | The module has no firmware, or the baud rate is incorrect          |
| "the module reports a radio failure: ..."     | The ESP32 cannot set up the DW3000; the text gives the step that failed |
| "the module does not answer"                 | The module sent no status for 3 s: no power, or the firmware stopped |
| "a second module has the same address"        | Two modules of this computer have firmware with the same address   |
| "the module is not a module of this vehicle"  | The address of the firmware is not in `modules.addresses` for this vehicle |
| `failed: no_response` increases               | The vehicle module has no power, a different address, or is out of range |
| `failed: tx_late` or `failed: no_report` increases | The reply delay is too short (`docs/bringup.md`, step 3). Use `double_sided: false` to continue the test |
| `bad frames` increases                        | Noise on the serial line                                           |

To see if the vehicle module hears the polls, connect it to a second USB port
for the table check and start a second node that only monitors it:

```sh
ros2 run dwm3000_ros dwm3000_node --ros-args -r __node:=vehicle_module \
  -p vehicle_id:=1 -p "ports:=['/dev/ttyUSB1']" \
  -p "modules.addresses:=[16, 32]" -p "modules.vehicle_ids:=[0, 1]" \
  -p "modules.tag_indices:=[0, 0]"
```

`module: polls answered` in its diagnostics increases with each poll that the
vehicle module answers.

## Recording

Source the workspace in the terminal of the recorder, or the recorder does not
know the type of `/uwb/range_detail`.

```sh
ros2 bag record -o range_test_1 /uwb/range /uwb/range_detail /diagnostics
```

Add the topics that give the position of the vehicle and of the ground module
if they are available; the ranges have no reference without them.

## After the test

```sh
ros2 run dwm3000_ros bag_to_csv.py range_test_1
```

The script writes `range_test_1.csv` with one line for each range and prints
the statistics of the recording. `docs/range_characterization.md` gives the
recordings that set the range model of the estimator, and the options of the
script for them.
