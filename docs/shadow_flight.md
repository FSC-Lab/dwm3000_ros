# Shadow flight: record the inputs of the estimator

This procedure records, in one manual flight, all inputs that the colosys
estimator needs. The estimator then runs offline on the recording. Nothing in
this procedure sends a command to the autopilot.

The ground module stands in for the leader (vehicle 0): it has a fixed, known
position and needs only power. The flying vehicle is the follower (vehicle 1).
Its companion computer runs the driver and records the ranges and the topics
of the autopilot in one clock.

## Before the flight day

- Mount the vehicle module upright (`hardware/uwb_mount.scad`), in the same
  orientation as the ground module. A module that lies flat gives 20 times
  the noise and loses the link at short range.
- Build this repository and `colosys_msgs` on the companion computer
  (`README.md`).
- Do not install or start the package `colosys_policy_bridge` on the vehicle
  computer.

## Checks on the vehicle computer, on the ground

`record_shadow.sh` does the checks 1 to 4 and starts the driver and the
recorder. It does not record if a necessary check fails:

```sh
ros2 run dwm3000_ros record_shadow.sh trial --checks-only
ros2 run dwm3000_ros record_shadow.sh flight_a
```

`--config` selects a different parameter file (two tags), `--ports` the serial
ports, and `--help` gives all options. The script puts the recording, the log
of the driver, the results of the checks and the state of the clock in
`~/uwb_data/<date>/<name>`. Stop it with Ctrl-C. The checks by hand are:


1. The topics of the autopilot exist and have messages:

   ```sh
   ros2 topic hz /fmu/out/sensor_combined
   ros2 topic echo /fmu/out/vehicle_magnetometer --once
   ```

   Write down the rate of `sensor_combined`. The estimator needs 100 Hz or
   more. If `vehicle_magnetometer` does not exist, make a note; the estimator
   can then use the attitude for the heading.
2. The time of the autopilot topics is the clock of the computer. The two
   numbers of this command must be equal within some milliseconds:

   ```sh
   ros2 topic echo /fmu/out/sensor_combined --field timestamp --once; date +%s%6N
   ```

   If the first number is small (time since the start of the autopilot), the
   time synchronisation of the uXRCE-DDS client is off (`UXRCE_DDS_SYNCT`).
   Set it on. Record in all cases; `timesync_status` lets the offline run
   correct the time.
3. Start the driver. The vehicle module must be 0x20 and the ground module
   0x10:

   ```sh
   ros2 launch dwm3000_ros dwm3000.launch.xml \
     params_file:=$(ros2 pkg prefix dwm3000_ros)/share/dwm3000_ros/config/follower_initiator.yaml
   ```

   The log of the node shows the rate of the link each 5 s. It must be near
   20 Hz with the vehicle near the ground module.
4. No program sends commands to the autopilot. This command must print
   nothing:

   ```sh
   for t in $(ros2 topic list | grep '/fmu/in/'); do
     n=$(ros2 topic info "$t" | awk '/Publisher count/ {print $3}')
     [ "$n" != "0" ] && echo "PUBLISHER ON $t: $n"
   done
   ```

5. Record for 10 s, stop, and examine the recording with `ros2 bag info`.
   Each topic must have messages. A topic without messages cannot be
   repaired after the flight.

## Recording

Source the workspace in the terminal of the recorder. Change the prefix
`/fmu` if the vehicle uses a namespace.

```sh
ros2 bag record -s mcap -o shadow_$(date -u +%Y%m%dT%H%M%S) \
  /fmu/out/sensor_combined /fmu/out/vehicle_attitude /fmu/out/vehicle_magnetometer \
  /fmu/out/vehicle_gps_position /fmu/out/sensor_gps /fmu/out/vehicle_local_position \
  /fmu/out/vehicle_status /fmu/out/timesync_status /fmu/out/vehicle_control_mode \
  /uwb/range /uwb/range_detail /diagnostics
```

Keep the log of the autopilot (ULog) of the same flight. It is the
independent reference.

## Flight

The pilot flies in a manual or a position mode for the full flight.

1. Survey: put the vehicle at the ground module for 30 s with a GNSS fix.
   Measure the offset between the two antennas. Do not remove the power of
   the autopilot after this step.
2. Move the vehicle to the take-off point. Rest for 10 s, take off, hover
   steadily for 10 s.
3. Stay 1.5 m to 5 m from the ground module for a minimum of 3 minutes: circles
   or figures of eight around and above the module at approximately 1 m/s,
   with changes of height of 1 m to 2 m. The estimator needs a horizontal
   relative speed of 0.9 m/s for 10 s to start. Flight at more than 10 m has
   no value.
4. Stop the ranging on purpose one time for approximately 5 s and one time
   for 20 s (remove the power of the ground module, or put a shield around
   it). Write down the times.
5. Land. Rest for 30 s.

## After the flight

- Copy the bag, the ULog and the notes together.
- Ranges against the motion of the vehicle, in some minutes. The recorded
  topics of the autopilot have the clock of the ranges:

  ```sh
  uv run dwm3000_ros/scripts/flight_analysis.py --bag <dir>/bag \
    --survey <start> <end> --survey-offset <forward> <right> <down> --plot flight.png
  ```

  This reads an MCAP recording directly, on any computer, without ROS. If the
  recording is not MCAP, write CSV files on a computer that has ROS and
  `px4_msgs`, and use them:

  ```sh
  ros2 run dwm3000_ros bag_to_csv.py <dir>/bag --motion
  uv run dwm3000_ros/scripts/flight_analysis.py <dir>/bag.csv --motion <dir>/bag ...
  ```

  `--survey` is the time of the rest at the ground module, in seconds from
  the first range. `--survey-offset` is the position of the ground antenna
  from the flight controller during that rest, in the body frame of the
  autopilot (forward, right, down). `--lever` is the position of the vehicle
  antenna in the same frame. With two tags, use `--pair` for each pair of
  modules. The script gives the range bias against the surveyed position,
  the noise, the outliers, the success rate against distance and elevation,
  and, if the flight has fast passes, the delay of the range stamps. A ULog
  in place of `--motion` also works, but its clock is not that of the ranges.
- The colosys estimator runs on the bag offline. Its results are: the error
  of the relative position against the GNSS, the time to the first ready
  state, and the reaction to the two stops of the ranging.
