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

- The log of the autopilot (PX4 ULog) is the reference in flight. It is good
  for motion during some seconds (velocity, change of height, attitude). Its
  absolute position (approximately 1 m) is not a reference for the bias.
- A measured distance between the antennas while the vehicle rests is the
  reference for the bias.
- A bias in flight needs RTK or motion capture.

## Minimal test: one mission

Use this test when the ground module has no fixed, surveyed mount. A mission
of the autopilot is better than manual flight: it gives constant speeds and a
geometry that can be repeated.

### Set-up

- Put the ground module 1 m to the side of the take-off point. The take-off
  point is the origin of the local frame of the autopilot, thus the position
  of the module is known without a survey. Measure the offset and the height
  of the antenna above the ground, and write them down.
- Put the module on an object that lifts it from the ground (a box, a case),
  with its antenna vertical, not on metal and not on the computer.
- The computer and all persons must be a minimum of 5 m to the side, and not
  below the flight line.
- Put the vehicle module where it will be on the vehicles of the formation,
  with its antenna vertical in level flight.
- Record the log of the autopilot. Keep the clock of the ground computer on
  NTP and make a note of its offset.
- Do not change the offsets, the rate or the mode during the test. Do not
  filter or remove data from the recording.

### Mission (approximately 5 minutes)

| Step | What to do | Gives |
| ---- | ---------- | ----- |
| 1 | Vehicle on the ground at the take-off point, motors off, 60 s of ranging | Go or no-go: success rate, noise and correlation in time at approximately 1 m |
| 2 | Take off, climb vertically to 3 m, hold 30 s | The geometry of the formation: one vehicle above the other |
| 3 | Climb vertically to 10 m, hold 10 s, descend to 4 m | Change of the range against the change of the height: scale and stamps |
| 4 | At 4 m height, fly a straight line through the point above the take-off point, from 10 m on one side to 10 m on the other side: 2 laps at 1 m/s and 2 laps at 3 m/s | Elevation from 20 to 90 degrees in each pass; delay of the stamps, outliers and gaps in motion |
| 5 | Land at the take-off point. Motors off, 60 s of ranging | Drift and repeatability against step 1 |

If only a part is possible, do steps 1, 2 and 4.

### Limits of the minimal test

State these limits with the results:

- Only one distance has a measured reference (steps 1 and 5), thus the test
  gives no bias against distance.
- A module near the ground receives reflections from the ground. The noise
  and the bias can be larger than between two vehicles in the air.
- The test has no yaw turns and no rest with the motors on.

## Extended test: flight card with a fixed ground module

Use this test when the ground module can be on a tripod at a fixed position
and there is time for a manual flight with rests on pads.

### Set-up

- Put the ground module on a tripod or a pole, with its antenna vertical and
  a minimum of 1.5 m above the ground, away from metal and from persons.
- Use a long USB cable. The operator and the computer must be a minimum of
  3 m to the side, and not between the antennas.
- Make marks on the ground at 2 m, 5 m and 10 m from the base of the tripod,
  on one line. Put a pad on each mark (a box or a small table that is not
  metal, 0.5 m high or more).
- Survey: before the first take-off, put the vehicle at the tripod or adjacent
  to it for 30 s with a GNSS fix. This gives the position of the ground
  antenna in the local frame of the autopilot. Do not remove the power of the
  autopilot between the survey and the flight.
- In the measured segments, do not fly lower than 1.5 m above the ground. No
  person must be near the tripod in segment C. Do not range at less than
  0.3 m.
- Speak or write the letter of each segment and its time.

### Flight card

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

## Analysis

- Rests (steps 1 and 5; segments A, B, I): use the slant range between the
  antennas as the true distance (the measured distance and the difference of
  the antenna heights). Calculate the
  mean error, the standard deviation, the robust standard deviation, the
  outliers, the correlation in time, the success rate and the gaps.
- Hover (step 2; segments C, D, G): the vehicle moves some decimetres in a hover, thus the standard
  deviation of the range is not the noise. Subtract the distance to the
  position of the ground antenna from the local position of the autopilot. Then
  subtract a slow offset for each segment. The remainder gives the noise, the
  outliers and the correlation against elevation, yaw and distance. The offset
  of a segment is limited by the GNSS; it is not a bias.
- Vertical line (step 3; segment E): the change of the range must be equal to the change of the height, with
  a slope of 1 within 1 %.
- Passes (step 4; segment F): the correlation between the rate of the range and the line-of-sight
  velocity of the autopilot gives the delay of the range stamps. The pass
  nearest to the tripod is the most sensitive. A delay of more than 20 ms is
  important for the estimator.
- All parts: rate against 20 ranges each second, failures by cause (from
  `/diagnostics`), gaps longer than 0.25 s, 0.5 s and 2 s, time from the
  measurement stamp to the receive stamp, clock offset of the radio against
  time, and receive power against distance and elevation.

The analysis with the log of the autopilot is not in
`bag_to_csv.py`. Keep the CSV files, the log of the autopilot and the log of
the segment times together.

## What two modules cannot answer

- The spread of the bias between tag pairs needs two or more pairs.
- Lever arms and the geometry of more than one tag on a vehicle.
- The range gate and the alarm thresholds of the estimator. They need the
  filter; the recordings can be replayed for them.

## Stop and correct before you continue

- Less than 90 % of the requests give a range while the vehicle rests (step 1,
  or the 2 m pad).
- The standard deviation at rest is more than 0.3 m.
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
  --distance 1.1 --label "step 1: rest at the take-off point" --summary summary.csv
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
