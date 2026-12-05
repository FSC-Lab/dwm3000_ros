#!/usr/bin/env python3
# /// script
# requires-python = ">=3.10"
# dependencies = ["numpy", "scipy", "pyulog", "matplotlib"]
# ///
"""Compares the ranges of a flight with the log of the autopilot (PX4 ULog).

The script needs no ROS. Its input is the CSV file of `bag_to_csv.py` and the
ULog of the vehicle. Run it with uv, which installs the Python packages:

    uv run flight_analysis.py flight.csv log.ulg --ground-offset 0 1.0 -0.3 \
        --plot flight.png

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


class Flight:
    """The motion of the vehicle from the ULog, on the time base of the ranges."""

    def __init__(self, path, t0, lever):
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
        self.t_p = lp["timestamp_sample"] / 1e6 + shift
        self.pos = np.c_[lp["x"], lp["y"], lp["z"]]
        self.speed = np.linalg.norm(np.c_[lp["vx"], lp["vy"], lp["vz"]], axis=1)
        att = log.get_dataset("vehicle_attitude").data
        t_a = att["timestamp_sample"] / 1e6 + shift
        quat = np.c_[att["q[1]"], att["q[2]"], att["q[3]"], att["q[0]"]]
        self.slerp = Slerp(t_a, Rotation.from_quat(quat))
        self.lever = np.asarray(lever)
        self.start = max(self.t_p[0], t_a[0])
        self.end = min(self.t_p[-1], t_a[-1])
        land = log.get_dataset("vehicle_land_detected").data
        t_l = land["timestamp"] / 1e6 + shift
        flying = np.flatnonzero(~land["landed"].astype(bool))
        self.takeoff = t_l[flying[0]] if len(flying) else np.inf

    def antenna(self, t):
        """Position of the vehicle antenna in the local frame at the times t."""
        t = np.clip(t, self.start, self.end)
        p = np.column_stack([np.interp(t, self.t_p, self.pos[:, i]) for i in range(3)])
        return p + self.slerp(t).apply(self.lever)

    def origin_at_rest(self):
        rest = self.t_p < min(self.takeoff - 1.0, self.t_p[0] + 30.0)
        if rest.sum() < 5:
            rest = self.t_p < self.t_p[0] + 2.0
        return self.pos[rest].mean(axis=0)


def fit(flight, t, r, ground):
    """Fits bias and dt, and the ground position if `ground` is None."""

    def unpack(x):
        return (x[:3], x[3], x[4]) if ground is None else (ground, x[0], x[1])

    def residual(x):
        p, bias, dt = unpack(x)
        return np.linalg.norm(flight.antenna(t + dt) - p, axis=1) + bias - r

    options = dict(loss="soft_l1", f_scale=0.15, diff_step=1e-4)
    if ground is not None:
        best = least_squares(residual, [0.0, 0.0], x_scale=[0.1, 0.05], **options)
    else:
        start = flight.antenna(t[:1])[0]
        best = None
        # The range does not tell on which side the module is: try all sides.
        for d in ([5, 0, 0], [-5, 0, 0], [0, 5, 0], [0, -5, 0]):
            s = least_squares(
                residual, np.r_[start + d, 0.0, 0.0], x_scale=[1, 1, 1, 0.1, 0.05], **options
            )
            if best is None or s.cost < best.cost:
                best = s
    res = residual(best.x)
    cov = np.linalg.pinv(best.jac.T @ best.jac) * robust_sd(res) ** 2
    p, bias, dt = unpack(best.x)
    return np.asarray(p, float), bias, dt, np.sqrt(np.diag(cov))


def slow_part(t, values):
    """Median of the values in a window around each time."""
    out = np.empty_like(values)
    lo = np.searchsorted(t, t - TREND_WINDOW / 2)
    hi = np.searchsorted(t, t + TREND_WINDOW / 2)
    for i in range(len(t)):
        out[i] = np.median(values[lo[i] : hi[i]])
    return out


def rate_lag(t, r, model, step=0.005, span=0.5):
    """Time shift of the model that makes its rate most equal to that of r."""
    close = np.diff(t) < 0.08
    rate = np.diff(r)[close]
    if len(rate) < 50:
        return np.nan
    lags = np.arange(-span, span + step, step)
    score = [np.corrcoef(rate, np.diff(model(t + lag))[close])[0, 1] for lag in lags]
    return lags[int(np.argmax(score))]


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
    parser.add_argument("ranges", help="CSV file of bag_to_csv.py")
    parser.add_argument("ulog", help="ULog of the vehicle")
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
    parser.add_argument("--plot", help="PNG file for the figures")
    parser.add_argument("--output", help="CSV file of the residuals (default: <ranges>_residuals.csv)")
    args = parser.parse_args()

    data = load_ranges(args.ranges)
    t0 = data["stamp"][0]
    flight = Flight(args.ulog, t0, args.lever)
    t_all = data["stamp"] - t0
    inside = (t_all > flight.start + 1) & (t_all < flight.end - 1)
    print(f"ranges in the time of the ULog: {inside.sum()} of {len(t_all)}")
    if inside.sum() < 50:
        sys.exit("too few ranges in the time of the ULog")
    t = t_all[inside]
    r = data["raw_range"][inside]
    power = data["first_path_power"][inside]
    ids = data["request_id"][inside]

    rest = flight.origin_at_rest()
    ground = rest + np.asarray(args.ground_offset) if args.ground_offset else None
    p, bias, dt, sd = fit(flight, t, r, ground)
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
    print(f"time offset dt: {dt * 1e3:+.0f} ms (positive: the range stamps are early against the ULog)")
    lag = rate_lag(t, r, lambda tt: np.linalg.norm(flight.antenna(tt) - p, axis=1))
    print(f"time offset from the rate of the range: {lag * 1e3:+.0f} ms")
    print("  the delay of the UTC message of the GNSS is a part of the two time offsets")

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
