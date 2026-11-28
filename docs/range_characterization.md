# Range characterization

This procedure collects the data that sets the range model of the colosys
estimator and of its simulator (`range_sim_node`). Do the checks of
`docs/bringup.md` first. `docs/flight_test.md` gives the commands to run the
driver and to record.

## What the estimator assumes

The data is compared with these assumptions:

- Range noise with a standard deviation of approximately 0.12 m, white in
  time, plus a bias for each tag pair that changes slowly.
- 20 ranges each second, with rare outliers.
- A gap of 0.5 s in the ranges decreases the health of the estimator; a gap of
  2 s stops its use.
- The vehicles fly 1 m to 2 m apart, frequently one above the other
  (elevation more than 60 degrees), at a relative speed of 1 m/s to 3 m/s.

Thus short distance, steep elevation and motion are the important conditions.
Long distance is not.

## Reference

- For goals 1 to 3, use a tape measure and fixed mounts (1 cm to 2 cm). Measure
  between the antennas.
- The GNSS position of an autopilot (approximately 1 m) is not a reference for
  the range. Its velocity (approximately 0.1 m/s) is sufficient to find the
  delay of the range stamps (goal 5).
- A bias in flight needs RTK or motion capture.

## Rules for all recordings

- Record one bag for each condition. Do not change the offsets, the rate or
  the mode during a recording.
- Put the two antennas a minimum of 1.5 m above the ground, away from metal
  and from the screen of the computer. Do not stand in or near the line of
  sight.
- Do not range at less than 0.3 m.
- Write down for each recording: distance, heights, yaw of the vehicle,
  orientation of each antenna, motors on or off, firmware commit,
  configuration file and range offsets.
- Do not filter or remove data from a recording.
- Let the modules become warm before the first recording. Make a note if the
  range at a fixed distance changes while the modules become warm.

## Goals, in the sequence of their value

If the time is short, do goal 1, the elevation part of goal 3, and goal 4.

### Goal 1: noise, bias and correlation at short distance

- Set-up: vehicle on a stand, motors off, clear line of sight, the two antennas
  vertical.
- Distances: 1.0 m, 1.5 m, 2.0 m, 3.0 m, 5.0 m and 10.0 m.
- Duration: 60 s for each distance (approximately 1200 ranges).
- Result: the noise at short distance and its increase with distance, the bias
  against distance, the fixed range offset, and the correlation of the error in
  time. The estimator assumes white noise; correlated noise is the most
  important thing to find.

### Goal 2: effect of the vehicle in operation

- Set-up: the mount of goal 1 at 2.0 m.
- Conditions: motors off, then motors on (vehicle held down, or a low hover at
  a marked position).
- Result: change of the noise, of the failures and of the gaps.

### Goal 3: antenna orientation and elevation

- Yaw: at 2.0 m, turn the vehicle through 360 degrees in steps of 45 degrees,
  20 s for each step.
- Elevation: put the vehicle module at 0, 30, 60 and near 90 degrees above
  the ground module, at a range of approximately 2 m. At 90 degrees the body
  of the vehicle must be between the two antennas, as it is in formation
  flight.
- Result: the bias against elevation, and the noise and the failure rate when
  one vehicle is above the other. This is the most important geometry.

### Goal 4: link and timing

All recordings give these values:

- The rate against 20 ranges each second, and the failures by cause (from
  `/diagnostics`).
- The number of gaps longer than 0.25 s, 0.5 s and 2 s.
- The time from the measurement stamp to the receive stamp.
- The clock offset that the radio reports, against time and temperature.
- Stamps that do not increase.

### Goal 5: motion

- Passes at 1 m/s to 3 m/s between 2 m and 10 m.
- Hover for 20 s at approximately 2 m, 5 m and 10 m.
- Some passes above the ground antenna at a height of 2 m to 3 m.
- Record the log of the autopilot (attitude, local position, GNSS with UTC
  time, armed state, battery) in the same session. If the autopilot gives ROS
  topics, record them in the same bag.
- Keep the clock of the ground computer on NTP or GNSS time.
- Result without a precise reference: outliers and gaps against speed,
  attitude and distance, and the delay of the range stamps from the
  correlation between the rate of the range and the line-of-sight velocity. A
  delay of more than 20 ms is important for the estimator.

## What two modules cannot answer

- The spread of the bias between tag pairs needs two or more pairs. A partial
  answer: exchange the two modules and repeat the 2.0 m point of goal 1. The
  change is the difference between the offsets of the two modules.
- Lever arms and the geometry of more than one tag on a vehicle.
- The range gate and the alarm thresholds of the estimator. They need the
  filter; the recordings can be replayed for them.

## Stop and correct before you continue

- Less than 90 % of the requests give a range at 2 m with a clear line of
  sight.
- The standard deviation at a fixed distance is more than 0.3 m.
- Single-sided and double-sided ranges are different by metres (`docs/bringup.md`,
  step 4).
- Measurement stamps jump or do not increase.
- `failed: tx_late` or `failed: no_report` increase continuously.

## Statistics

`bag_to_csv.py` writes the ranges of a recording to a CSV file and calculates
the values for one condition:

```sh
ros2 run dwm3000_ros bag_to_csv.py static_2m0 --distance 2.0 \
  --label "2.0 m, motors off, antennas vertical" --summary summary.csv
```

`summary.csv` gets one line for each recording: number of ranges and of
requests, success rate, mean error against `--distance`, standard deviation,
robust standard deviation (1.4826 times the median absolute deviation),
fraction and size of the outliers (more than 4 robust standard deviations from
the median), correlation at 1 and 20 samples, gaps, stamp latency, clock
offset and receive power.

The values for the simulator come from the table: `noise.sigma` from the
standard deviation at short distance, `noise.sigma_slope` from its increase
with distance, `noise.dist_bias` and `noise.elev_bias` from the mean error
against distance and elevation, `noise.outlier_prob` and `noise.outlier_scale`
from the outliers. Keep the CSV files of the ranges.
