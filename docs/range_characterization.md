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

- A tape measure gives the reference for the bias: the vehicle rests on pads
  at measured distances (segments A, B and I).
- The log of the autopilot (PX4 ULog) is the reference in flight. It is good
  for motion during some seconds (velocity, change of height, attitude). Its
  absolute position (approximately 1 m) is not a reference for the bias.
- A bias in flight needs RTK or motion capture.

## Set-up

- Put the ground module on a tripod or a pole, with its antenna vertical and
  a minimum of 1.5 m above the ground, away from metal and from persons.
- Use a long USB cable. The operator and the computer must be a minimum of
  3 m to the side, and not between the antennas.
- Put the vehicle module where it will be on the vehicles of the formation,
  with its antenna vertical in level flight. Make a photograph of the two
  mounts.
- Make marks on the ground at 2 m, 5 m and 10 m from the base of the tripod,
  on one line. Put a pad on each mark (a box or a small table that is not
  metal, 0.5 m high or more).
- Survey: before the first take-off, put the vehicle at the tripod or adjacent
  to it for 30 s with a GNSS fix. This gives the position of the ground
  antenna in the local frame of the autopilot. Do not remove the power of the
  autopilot between the survey and the flight.
- Keep the clock of the ground computer on NTP, and make a note of its offset.
  The log of the autopilot has the UTC time of the GNSS.
- If telemetry of the vehicle gives ROS topics on the ground computer, record
  them in the same bag.

## Rules

- Do not change the offsets, the rate or the mode during a flight.
- Do not stand, and do not put the computer, between or adjacent to the
  antennas. No person must be near the tripod in segment C.
- In the measured segments, do not fly lower than 1.5 m above the ground.
- Do not range at less than 0.3 m.
- Speak or write the letter of each segment and its time. Write down the
  heights of the two antennas, the yaw of the vehicle, the firmware commit,
  the configuration file and the range offsets.
- Do not filter or remove data from a recording.

## Flight card

The segments are in the sequence of their value. If the time is short, do A
(2 m only), C and F.

| Segment | What to do | Gives |
| ------- | ---------- | ----- |
| A | Vehicle on the 2 m, 5 m and 10 m pads, motors off, nose to the tripod, 60 s each | Noise, bias and correlation in time against the tape |
| B | Vehicle on the 2 m pad, armed, propellers at idle, 60 s | Effect of the motors |
| C | Hover at 3 m to 4 m directly above the tripod for 30 s. Then hold the same height at horizontal distances of approximately 1.3 m and 4 m (elevation 60 and 30 degrees), 30 s each | The geometry of the formation: one vehicle above the other, with its body between the antennas |
| D | Hover 5 m from the tripod at 2 m to 3 m height. Yaw slowly through 360 degrees two times, 30 s for each turn | Effect of the antenna orientation |
| E | Above the tripod, climb slowly from 3 m to 10 m and descend, two times | Scale of the range and a check of the stamps |
| F | Fly a straight line that goes 2 m to 3 m from the tripod, forward and back: 6 passes at 1 m/s and 6 passes at 3 m/s | Delay of the stamps, outliers and gaps in motion |
| G | Hover at slant ranges of approximately 2 m, 5 m and 10 m, 20 s each, nose to the tripod | Noise in flight against distance |
| H | Only with sufficient battery: fly away on the line until the ranging stops, then come back | Maximum range, and how the failure shows |
| I | After the landing: vehicle on the 2 m pad for 60 s | Drift and repeatability against segment A |

## Analysis of each segment

- A, B, I: use the slant range between the antennas as the true distance (the
  taped distance and the difference of the antenna heights). Calculate the
  mean error, the standard deviation, the robust standard deviation, the
  outliers, the correlation in time, the success rate and the gaps.
- C, D, G: the vehicle moves some decimetres in a hover, thus the standard
  deviation of the range is not the noise. Subtract the distance to the
  surveyed antenna position from the local position of the autopilot. Then
  subtract a slow offset for each segment. The remainder gives the noise, the
  outliers and the correlation against elevation, yaw and distance. The offset
  of a segment is limited by the GNSS; it is not a bias.
- E: the change of the range must be equal to the change of the height, with
  a slope of 1 within 1 %.
- F: the correlation between the rate of the range and the line-of-sight
  velocity of the autopilot gives the delay of the range stamps. The pass
  nearest to the tripod is the most sensitive. A delay of more than 20 ms is
  important for the estimator.
- All segments: rate against 20 ranges each second, failures by cause (from
  `/diagnostics`), gaps longer than 0.25 s, 0.5 s and 2 s, time from the
  measurement stamp to the receive stamp, clock offset of the radio against
  time, and receive power against distance and elevation.

The analysis with the log of the autopilot (segments C to G) is not in
`bag_to_csv.py`. Keep the CSV files, the log of the autopilot and the log of
the segment times together.

## What two modules cannot answer

- The spread of the bias between tag pairs needs two or more pairs.
- Lever arms and the geometry of more than one tag on a vehicle.
- The range gate and the alarm thresholds of the estimator. They need the
  filter; the recordings can be replayed for them.

## Stop and correct before you continue

- Less than 90 % of the requests give a range on the 2 m pad.
- The standard deviation on a pad is more than 0.3 m.
- Single-sided and double-sided ranges are different by metres (`docs/bringup.md`,
  step 4).
- Measurement stamps jump or do not increase.
- `failed: tx_late` or `failed: no_report` increase continuously.

## Statistics

`bag_to_csv.py` writes the ranges of a recording to a CSV file and calculates
the values for one segment. `--start` and `--end` select the segment in
seconds from the first range of the recording; the script prints the UTC time
of that first range.

```sh
ros2 run dwm3000_ros bag_to_csv.py flight_1 --start 120 --end 180 \
  --distance 2.1 --label "A: pad at 2 m, motors off" --summary summary.csv
```

`summary.csv` gets one line for each segment: number of ranges and of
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
