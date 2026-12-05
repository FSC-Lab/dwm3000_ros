#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "scipy", "pyulog", "matplotlib", "mcap", "mcap-ros2-support"]
# ///
"""Compares the ranges of a flight with the log of the autopilot (PX4 ULog).

The script needs no ROS. Its input is the CSV file of `bag_to_csv.py` and the
motion of the vehicle: the ULog of the flight, or the files that
`bag_to_csv.py --motion` writes from the recorded autopilot topics. Run it
with uv, which installs the Python packages:

    uv run flight_analysis.py --bag flight_a/bag --survey 5 35 --plot flight.png
    uv run flight_analysis.py flight.csv log.ulg --plot flight.png
    uv run flight_analysis.py bag.csv --motion bag --survey 5 35 --plot flight.png

`--bag` reads an MCAP recording of `record_shadow.sh` directly: the ranges and
the recorded position and attitude of the autopilot. It needs no ROS and no
message packages.

With the recorded topics, the ranges and the motion have the same clock, thus
the time offset dt of the fit is the delay of the range stamps.

Model: range = |p_vehicle(t + dt) + R(t + dt) * lever - p_ground| + bias.

The position of the ground antenna is given with --ground-offset (north,
east, down from the vehicle at rest before the take-off) or, without that
option, it is an unknown of the fit. The fit also gives a range bias and the
time offset dt between the range stamps and the ULog.

The position of the autopilot has an error of approximately 1 m that changes
slowly. Thus the script gives two values for each condition: the median
residual, which that error limits, and the noise after the removal of the slow
part, which it does not limit.
"""

import argparse
import csv
import sys

import numpy as np
from pyulog import ULog
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation, Slerp

DISTANCE_BINS = [0, 2, 5, 10, 20, 50, 200]
ELEVATION_BINS = [-90, 0, 20, 40, 60, 80, 90.01]
# Time of the window that gives the slow part of the residual [s].
TREND_WINDOW = 5.0
# The time offset from the fast part of the residual is used if the standard
# deviation increases by this fraction 50 ms from the best offset.
SHARPNESS_MIN = 0.05
# A sample is an outlier if its detrended residual is larger than this number
# of robust standard deviations.
OUTLIER_SIGMAS = 4.0


def robust_sd(values):
    values = np.asarray(values)
    return 1.4826 * np.median(np.abs(values - np.median(values))) if len(values) else np.nan


def load_ranges(path):
    with open(path, newline="") as file:
        rows = list(csv.DictReader(file))
    if not rows:
        sys.exit(f"{path} has no range")
    return {name: np.array([float(r[name]) for r in rows]) for name in rows[0]}


def read_mcap(path):
    """Reads the ranges and the motion from an MCAP recording.

    Returns (ranges, position, attitude): dictionaries of arrays with the
    columns of the CSV files of bag_to_csv.py.
    """
    import glob
    import os

    from mcap_ros2.reader import read_ros2_messages

    files = sorted(glob.glob(os.path.join(path, "*.mcap"))) if os.path.isdir(path) else [path]
    if not files:
        sys.exit(f"{path} has no MCAP file. For a different storage, use bag_to_csv.py --motion")
    ranges, position, attitude = [], [], []

    def seconds(stamp):
        return stamp.sec + stamp.nanosec * 1e-9

    for file in files:
        for m in read_ros2_messages(file):
            topic, msg = m.channel.topic, m.ros_msg
            if topic.endswith("/range_detail"):
                ranges.append(
                    (
                        seconds(msg.header.stamp),
                        seconds(msg.receive_stamp),
                        msg.request_id,
                        msg.initiator_address,
                        msg.responder_address,
                        msg.raw_range,
                        msg.first_path_power,
                    )
                )
            elif topic.endswith("/vehicle_local_position"):
                micros = msg.timestamp_sample or msg.timestamp
                position.append(
                    (micros * 1e-6, m.log_time_ns * 1e-9, msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz)
                )
            elif topic.endswith("/vehicle_attitude"):
                micros = msg.timestamp_sample or msg.timestamp
                attitude.append((micros * 1e-6, m.log_time_ns * 1e-9, *msg.q))
    if not ranges:
        sys.exit(f"{path} has no range_detail topic")
    if not position or not attitude:
        sys.exit(f"{path} has no vehicle_local_position and vehicle_attitude topics")

    def columns(rows, names):
        array = np.array(rows, float)
        return {name: array[:, i] for i, name in enumerate(names)}

    return (
        columns(
            ranges,
            ["stamp", "receive_stamp", "request_id", "initiator_address", "responder_address", "raw_range", "first_path_power"],
        ),
        columns(position, ["time", "receive_time", "x", "y", "z", "vx", "vy", "vz"]),
        columns(attitude, ["time", "receive_time", "qw", "qx", "qy", "qz"]),
    )


class Flight:
    """The motion of the vehicle, on the time base of the ranges."""

    def __init__(self, t_p, pos, speed, t_a, quat_xyzw, takeoff, lever):
        self.t_p, self.pos, self.speed = t_p, pos, speed
        self.slerp = Slerp(t_a, Rotation.from_quat(quat_xyzw))
        self.lever = np.asarray(lever)
        self.start = max(t_p[0], t_a[0])
        self.end = min(t_p[-1], t_a[-1])
        self.takeoff = takeoff

    @classmethod
    def from_csv(cls, prefix, t0, lever):
        """Reads <prefix>_position.csv and <prefix>_attitude.csv."""
        p = np.genfromtxt(prefix + "_position.csv", delimiter=",", names=True)
        a = np.genfromtxt(prefix + "_attitude.csv", delimiter=",", names=True)
        return cls.from_columns(p, a, t0, lever)

    @classmethod
    def from_columns(cls, p, a, t0, lever):
        """The motion from position and attitude columns in one clock."""

        def time_of(d):
            # The time of the autopilot is used if it is the clock of the
            # computer. If not (no time synchronisation), the arrival time.
            offset = np.median(d["receive_time"] - d["time"])
            if abs(offset) > 1.0:
                print(f"NOTE: the autopilot time is {offset:+.1f} s from the clock; the arrival time is used")
                return d["receive_time"] - t0
            return d["time"] - t0

        t_p = time_of(p)
        pos = np.c_[p["x"], p["y"], p["z"]]
        speed = np.linalg.norm(np.c_[p["vx"], p["vy"], p["vz"]], axis=1)
        # The first time with a speed of more than 0.5 m/s for 1 s.
        fast = speed > 0.5
        takeoff = np.inf
        for i in np.flatnonzero(fast):
            j = np.searchsorted(t_p, t_p[i] + 1.0)
            if j < len(t_p) and fast[i:j].all():
                takeoff = t_p[i]
                break
        quat = np.c_[a["qx"], a["qy"], a["qz"], a["qw"]]
        return cls(t_p, pos, speed, time_of(a), quat, takeoff, lever)

    @classmethod
    def from_ulog(cls, path, t0, lever):
        log = ULog(path)
        gps = log.get_dataset("sensor_gps").data
        # The UTC message arrives after the time of its fix, thus the largest
        # difference is the sample with the least delay. The delay that stays
        # is a part of dt.
        utc = gps["time_utc_usec"].astype(np.int64) - gps["timestamp"].astype(np.int64)
        if utc.max() <= 0:
            sys.exit("the ULog has no UTC time from the GNSS")
        shift = utc.max() / 1e6 - t0
        lp = log.get_dataset("vehicle_local_position").data
        t_p = lp["timestamp_sample"] / 1e6 + shift
        pos = np.c_[lp["x"], lp["y"], lp["z"]]
        speed = np.linalg.norm(np.c_[lp["vx"], lp["vy"], lp["vz"]], axis=1)
        att = log.get_dataset("vehicle_attitude").data
        t_a = att["timestamp_sample"] / 1e6 + shift
        quat = np.c_[att["q[1]"], att["q[2]"], att["q[3]"], att["q[0]"]]
        land = log.get_dataset("vehicle_land_detected").data
        t_l = land["timestamp"] / 1e6 + shift
        flying = np.flatnonzero(~land["landed"].astype(bool))
        takeoff = t_l[flying[0]] if len(flying) else np.inf
        return cls(t_p, pos, speed, t_a, quat, takeoff, lever)

    def antenna(self, t):
        """Position of the vehicle antenna in the local frame at the times t."""
        t = np.clip(t, self.start, self.end)
        p = np.column_stack([np.interp(t, self.t_p, self.pos[:, i]) for i in range(3)])
        return p + self.slerp(t).apply(self.lever)

    def origin_at_rest(self, window=None):
        """Mean position of the vehicle in a time window, or before the take-off."""
        if window is not None:
            rest = (self.t_p >= window[0]) & (self.t_p <= window[1])
            if rest.sum() < 5:
                sys.exit("the motion has no data in the survey window")
            spread = self.pos[rest].std(axis=0).max()
            if spread > 0.5:
                print(f"NOTE: the vehicle moved in the survey window (standard deviation {spread:.2f} m)")
        else:
            rest = self.t_p < min(self.takeoff - 1.0, self.t_p[0] + 30.0)
            if rest.sum() < 5:
                rest = self.t_p < self.t_p[0] + 2.0
        return self.pos[rest].mean(axis=0)

    def rotation_at_rest(self, window):
        return self.slerp(np.clip(np.mean(window), self.start, self.end))


def fit(flight, t, r, ground, dt=None):
    """Fits the range bias, the ground position if `ground` is None, and the
    time offset if `dt` is None. Returns (position, bias, dt, formal sd)."""
    n_pos = 0 if ground is not None else 3

    def unpack(x):
        p = ground if ground is not None else x[:3]
        return p, x[n_pos], (dt if dt is not None else x[n_pos + 1])

    def residual(x):
        p, bias, shift = unpack(x)
        return np.linalg.norm(flight.antenna(t + shift) - p, axis=1) + bias - r

    options = dict(loss="soft_l1", f_scale=0.15, diff_step=1e-4)
    tail = [0.0] if dt is not None else [0.0, 0.0]
    scale = [1, 1, 1][:n_pos] + ([0.1] if dt is not None else [0.1, 0.05])
    if ground is not None:
        best = least_squares(residual, tail, x_scale=scale, **options)
    else:
        start = flight.antenna(t[:1])[0]
        best = None
        # The range does not tell on which side the module is: try all sides.
        for d in ([5, 0, 0], [-5, 0, 0], [0, 5, 0], [0, -5, 0]):
            s = least_squares(residual, np.r_[start + d, tail], x_scale=scale, **options)
            if best is None or s.cost < best.cost:
                best = s
    res = residual(best.x)
    cov = np.linalg.pinv(best.jac.T @ best.jac) * robust_sd(res) ** 2
    p, bias, shift = unpack(best.x)
    return np.asarray(p, float), bias, shift, np.sqrt(np.diag(cov))


def slow_part(t, values):
    """Median of the values in a window around each time."""
    out = np.empty_like(values)
    lo = np.searchsorted(t, t - TREND_WINDOW / 2)
    hi = np.searchsorted(t, t + TREND_WINDOW / 2)
    for i in range(len(t)):
        out[i] = np.median(values[lo[i] : hi[i]])
    return out


def time_offset(flight, t, r, p, step=0.002, span=0.5):
    """Time shift of the motion that makes the fast part of the residual smallest.

    A time shift gives an error in proportion to the rate of the range, which
    changes fast in a pass. The error of the autopilot position changes
    slowly. Thus the fast part of the residual gives the time shift, and the
    position error does not move it. Returns (shift, sharpness): the
    sharpness is the increase of the standard deviation 50 ms from the best
    shift, as a fraction; a small value shows that the motion was too slow to
    give the time shift.
    """
    window = max(3, int(round(TREND_WINDOW / np.median(np.diff(t)))) | 1)
    kernel = np.ones(window) / window

    def fast_sd(shift):
        res = r - np.linalg.norm(flight.antenna(t + shift) - p, axis=1)
        fast = (res - np.convolve(res, kernel, mode="same"))[window:-window]
        # The standard deviation without the outliers. The median absolute
        # deviation is not used here: its smallest value is not at the true
        # shift when the error of a wrong shift is not Gaussian.
        keep = np.abs(fast - np.median(fast)) < OUTLIER_SIGMAS * robust_sd(fast)
        return fast[keep].std()

    shifts = np.arange(-span, span + step / 2, step)
    sd = np.array([fast_sd(shift) for shift in shifts])
    best = int(np.argmin(sd))
    away = sd[np.abs(shifts - shifts[best]) >= 0.05]
    sharpness = (away.min() / sd[best] - 1.0) if len(away) and sd[best] > 0 else 0.0
    # A parabola through the points near the smallest value gives the shift
    # between two steps.
    lo, hi = max(best - 10, 0), min(best + 11, len(shifts))
    if hi - lo >= 5:
        a2, a1, _ = np.polyfit(shifts[lo:hi], sd[lo:hi] ** 2, 2)
        if a2 > 0:
            return float(np.clip(-a1 / (2 * a2), shifts[lo], shifts[hi - 1])), sharpness
    return shifts[best], sharpness


def table(title, edges, key, sent_key, ok, detrended, residual, outlier, power):
    print(f"\n{title}")
    print("  bin            requests success      n  median res  noise sd  outliers  first path")
    for a, b in zip(edges, edges[1:]):
        m = (key >= a) & (key < b)
        sent = ((sent_key >= a) & (sent_key < b)).sum()
        if sent == 0:
            continue
        got = (m & ok).sum()
        line = f"  {a:6.0f}..{b:<6.0f} {sent:8d} {got / sent:7.1%} {m.sum():6d}"
        if m.sum() >= 5:
            line += (
                f" {np.median(residual[m]):+10.3f} {robust_sd(detrended[m]):9.3f}"
                f" {outlier[m].mean():9.2%} {np.nanmean(power[m]):9.1f}"
            )
        print(line)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("ranges", nargs="?", help="CSV file of bag_to_csv.py")
    parser.add_argument(
        "--bag",
        help="MCAP recording (directory or file) with the ranges and the autopilot "
        "topics; in place of the CSV file and of --motion",
    )
    parser.add_argument("ulog", nargs="?", help="ULog of the vehicle")
    parser.add_argument(
        "--motion",
        metavar="PREFIX",
        help="motion from the recorded topics: PREFIX_position.csv and "
        "PREFIX_attitude.csv of `bag_to_csv.py --motion`",
    )
    parser.add_argument(
        "--survey",
        nargs=2,
        type=float,
        metavar=("START", "END"),
        help="time window [s from the first range] in which the vehicle was at "
        "rest at the ground antenna. The ground antenna is then at the vehicle "
        "position of that window plus --survey-offset",
    )
    parser.add_argument(
        "--survey-offset",
        nargs=3,
        type=float,
        default=[0.0, 0.0, 0.0],
        metavar=("X", "Y", "Z"),
        help="ground antenna from the origin of the vehicle during the survey, "
        "in the body frame: forward, right, down [m]",
    )
    parser.add_argument(
        "--pair",
        nargs=2,
        metavar=("INITIATOR", "RESPONDER"),
        help="use only the ranges of one pair of modules (addresses, for example 0x20 0x10)",
    )
    parser.add_argument(
        "--lever",
        nargs=3,
        type=float,
        default=[0.0, 0.2, 0.03],
        metavar=("X", "Y", "Z"),
        help="vehicle antenna in the body frame: forward, right, down [m]",
    )
    parser.add_argument(
        "--ground-offset",
        nargs=3,
        type=float,
        metavar=("N", "E", "D"),
        help="ground antenna from the origin of the vehicle at rest before the "
        "take-off: north, east, down [m]. Without it the position is fitted",
    )
    parser.add_argument(
        "--ground",
        nargs=3,
        type=float,
        metavar=("N", "E", "D"),
        help="ground antenna in the local frame of the autopilot: north, east, down [m]",
    )
    parser.add_argument("--plot", help="PNG file for the figures")
    parser.add_argument("--output", help="CSV file of the residuals (default: <ranges>_residuals.csv)")
    args = parser.parse_args()

    bag_motion = None
    if args.bag:
        if args.ranges or args.ulog or args.motion:
            sys.exit("give --bag alone, without a CSV file, a ULog or --motion")
        data, *bag_motion = read_mcap(args.bag)
        args.motion = args.bag
        args.ranges = args.bag.rstrip("/") + ".csv"
    elif not args.ranges:
        sys.exit("give the CSV file of the ranges, or --bag")
    else:
        data = load_ranges(args.ranges)
    if args.pair:
        pair = [int(a, 0) for a in args.pair]
        keep = (data["initiator_address"] == pair[0]) & (data["responder_address"] == pair[1])
        if not keep.any():
            sys.exit("no range of that pair of modules")
        data = {name: values[keep] for name, values in data.items()}
        print(f"pair 0x{pair[0]:02X} -> 0x{pair[1]:02X}: {keep.sum()} ranges")
    t0 = data["stamp"][0]
    if (args.motion is None) == (args.ulog is None):
        sys.exit("give the ULog or --motion, not the two")
    if bag_motion:
        flight = Flight.from_columns(*bag_motion, t0, args.lever)
    elif args.motion:
        flight = Flight.from_csv(args.motion, t0, args.lever)
    else:
        flight = Flight.from_ulog(args.ulog, t0, args.lever)
    t_all = data["stamp"] - t0
    inside = (t_all > flight.start + 1) & (t_all < flight.end - 1)
    print(f"ranges in the time of the motion data: {inside.sum()} of {len(t_all)}")
    if inside.sum() < 50:
        sys.exit("too few ranges in the time of the motion data")
    t = t_all[inside]
    r = data["raw_range"][inside]
    power = data["first_path_power"][inside]
    ids = data["request_id"][inside]

    rest = flight.origin_at_rest()
    ground = rest + np.asarray(args.ground_offset) if args.ground_offset else None
    if args.ground:
        if args.ground_offset or args.survey:
            sys.exit("give one of --ground, --ground-offset and --survey")
        ground = np.asarray(args.ground)
    if args.survey:
        if args.ground_offset:
            sys.exit("give --survey or --ground-offset, not the two")
        ground = flight.origin_at_rest(args.survey) + flight.rotation_at_rest(args.survey).apply(
            args.survey_offset
        )
    # The position and the bias with no time shift, then the time shift from
    # the fast part of the residual, then the position and the bias again.
    p, bias, dt_joint, sd = fit(flight, t, r, ground)
    dt_fast, sharpness = time_offset(flight, t, r, p)
    if not args.motion:
        # The clock of the ULog is not that of the ranges: the fit gives the
        # offset between the two.
        dt = dt_joint
    else:
        # One clock. The fast part of the residual gives the time offset if
        # the range changed fast; if not, the offset is not known and is 0.
        dt = dt_fast if sharpness >= SHARPNESS_MIN else 0.0
        p, bias, _, sd = fit(flight, t, r, ground, dt)
    antenna = flight.antenna(t + dt)
    los = antenna - p
    model = np.linalg.norm(los, axis=1)
    # Positive elevation: the vehicle is above the ground antenna (down < 0).
    elevation = np.degrees(np.arcsin(np.clip(-los[:, 2] / model, -1, 1)))
    residual = r - model
    detrended = residual - slow_part(t, residual)
    noise = robust_sd(detrended)
    outlier = np.abs(detrended) > OUTLIER_SIGMAS * noise

    print(f"\nvehicle at rest before the take-off (local frame): north {rest[0]:.2f} east {rest[1]:.2f} down {rest[2]:.2f} m")
    how = "given" if ground is not None else "fitted"
    print(f"ground antenna ({how}): north {p[0]:.2f} east {p[1]:.2f} down {p[2]:.2f} m")
    d = p - rest
    print(f"  from the vehicle at rest: north {d[0]:+.2f} east {d[1]:+.2f} down {d[2]:+.2f} m, horizontal {np.hypot(d[0], d[1]):.2f} m")
    if ground is None:
        print(f"  formal sd of the position: {sd[0]:.2f} {sd[1]:.2f} {sd[2]:.2f} m; the height and the bias are coupled")
    print(f"range bias (measured minus model): {bias:+.3f} m (limited by the position of the autopilot)")
    if args.motion:
        if sharpness >= SHARPNESS_MIN:
            print(f"delay of the range stamps: {dt_fast * 1e3:+.0f} ms (positive: the stamps are early), from the fast part of the residual")
        else:
            print("delay of the range stamps: NOT determined; the range did not change fast. Fly passes near the ground antenna")
            print(f"  (fast part: {dt_fast * 1e3:+.0f} ms, fit of all data: {dt_joint * 1e3:+.0f} ms; the two are not reliable; 0 is used)")
    else:
        print(f"time offset between the range stamps and the ULog: {dt * 1e3:+.0f} ms (positive: the stamps are early)")
        print("  the delay of the UTC message of the GNSS is a part of it; it is not the delay of the stamps")

    slope, intercept = np.polyfit(model[~outlier], r[~outlier], 1)
    print(f"scale: range = {slope:.4f} * model {intercept:+.3f} m")
    print(f"residual (range minus model): median {np.median(residual):+.3f} m, robust sd {robust_sd(residual):.3f} m")
    print(f"noise after the removal of the slow part ({TREND_WINDOW:.0f} s): robust sd {noise:.3f} m, sd {detrended[~outlier].std():.3f} m without outliers")
    print(f"outliers (more than {OUTLIER_SIGMAS:.0f} robust sd): {outlier.sum()} of {len(r)} ({outlier.mean():.2%}), largest {np.abs(detrended).max():.2f} m")
    consecutive = np.diff(t) < 0.08
    pairs = detrended[:-1][consecutive], detrended[1:][consecutive]
    print(f"correlation of the noise at 1 sample: {np.corrcoef(*pairs)[0, 1]:+.2f}")

    # Each request has an identifier. A missing identifier is a failed
    # request; its time is between the ranges before and after it.
    sent_t = np.interp(np.arange(ids[0], ids[-1] + 1), ids, t)
    sent_ok = np.isin(np.arange(ids[0], ids[-1] + 1), ids)
    sent_los = flight.antenna(sent_t + dt) - p
    sent_dist = np.linalg.norm(sent_los, axis=1)
    sent_elev = np.degrees(np.arcsin(np.clip(-sent_los[:, 2] / sent_dist, -1, 1)))
    print(f"\nrequests: {len(sent_t)}, ranges: {sent_ok.sum()} ({sent_ok.mean():.1%})")
    ok = np.ones(len(r), bool)
    table("against the distance [m]", DISTANCE_BINS, model, sent_dist, ok, detrended, residual, outlier, power)
    table("against the elevation [deg]", ELEVATION_BINS, elevation, sent_elev, ok, detrended, residual, outlier, power)

    gaps = np.diff(t)
    print(f"\ngaps: {(gaps > 0.25).sum()} over 0.25 s, {(gaps > 0.5).sum()} over 0.5 s, {(gaps > 2).sum()} over 2 s, longest {gaps.max():.2f} s")
    for i in np.flatnonzero(gaps > 0.5)[:20]:
        print(f"  {gaps[i]:6.2f} s at {t[i]:7.1f} s, distance {model[i]:5.1f} m, elevation {elevation[i]:+4.0f} deg")

    output = args.output or args.ranges.replace(".csv", "_residuals.csv")
    np.savetxt(
        output,
        np.c_[t + t0, r, model, elevation, residual, detrended, outlier, power],
        delimiter=",",
        header="stamp,raw_range,model_distance,elevation_deg,range_minus_model,detrended,outlier,first_path_power",
        comments="",
    )
    print(f"\nresiduals -> {output}")

    if args.plot:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt

        fig, ax = plt.subplots(4, 1, figsize=(11, 13), constrained_layout=True)
        ax[0].plot(t, model + bias, "-", color="0.6", lw=1, label="model from the ULog")
        ax[0].plot(t, r, ".", ms=2, label="range")
        ax[0].plot(sent_t[~sent_ok], sent_dist[~sent_ok], "|", color="r", ms=6, label="failed request")
        ax[0].set(xlabel="time [s]", ylabel="range [m]")
        ax[0].legend(loc="upper left")
        ax[1].plot(t, residual, ".", ms=2, color="0.6", label="range minus model")
        ax[1].plot(t, detrended, ".", ms=2, label="slow part removed")
        ax[1].set(xlabel="time [s]", ylabel="residual [m]", ylim=(-1.5, 1.5))
        ax[1].legend(loc="upper left")
        ax[2].plot(elevation, detrended, ".", ms=2)
        ax[2].set(xlabel="elevation of the vehicle from the ground antenna [deg]", ylabel="noise [m]", ylim=(-0.5, 0.5))
        edges = np.array(DISTANCE_BINS)
        rate = [
            sent_ok[(sent_dist >= a) & (sent_dist < b)].mean() if ((sent_dist >= a) & (sent_dist < b)).any() else np.nan
            for a, b in zip(edges, edges[1:])
        ]
        ax[3].bar(range(len(rate)), rate, tick_label=[f"{a}-{b}" for a, b in zip(edges, edges[1:])])
        ax[3].set(xlabel="distance [m]", ylabel="success rate", ylim=(0, 1.05))
        fig.savefig(args.plot, dpi=110)
        print(f"figures -> {args.plot}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
