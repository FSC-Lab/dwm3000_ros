#!/usr/bin/env python3
"""Writes the ranges of a rosbag2 recording to a CSV file and prints statistics.

The script reads the dwm3000_msgs/msg/RangeDetail messages of one topic. It
writes one CSV line for each range and prints one block of statistics for each
pair of modules. With --summary it also adds one line for each pair to a
summary CSV file, so that many recordings give one table.

Give the true distance of a test condition with --distance. If one recording
has more than one condition, select each condition with --start and --end
(seconds from the first range of the recording).

Example:
    ros2 run dwm3000_ros bag_to_csv.py flight_1 --start 120 --end 180 \
        --distance 2.1 --label "A: pad at 2 m, motors off" --summary summary.csv
"""

import argparse
import csv
import datetime
import math
import os
import statistics
import sys

import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

FIELDS = [
    "stamp",
    "receive_stamp",
    "device_time",
    "request_id",
    "initiator_address",
    "responder_address",
    "tag_i",
    "tag_j",
    "double_sided",
    "raw_range",
    "range",
    "round1",
    "reply1",
    "round2",
    "reply2",
    "clock_offset_ppm",
    "rx_power",
    "first_path_power",
]

# A range is an outlier if it is farther from the median than this number of
# robust standard deviations.
OUTLIER_SIGMAS = 4.0


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def read_ranges(bag, topic):
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id=""),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise SystemExit(f"{bag} has no topic {topic}; it has: {', '.join(sorted(types))}")
    msg_type = get_message(types[topic])
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    while reader.has_next():
        _, data, _ = reader.read_next()
        yield deserialize_message(data, msg_type)


def write_motion(bag, prefix):
    """Writes the position and the attitude of the vehicle from the bag.

    The files are <prefix>_position.csv and <prefix>_attitude.csv, the input
    of `flight_analysis.py --motion`. `time` is the time of the autopilot
    sample and `receive_time` the time of the recording, the two in seconds.
    """
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=bag, storage_id=""),
        rosbag2_py.ConverterOptions("", ""),
    )
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    wanted = {}
    for name in types:
        if name.endswith("/vehicle_local_position"):
            wanted[name] = "position"
        elif name.endswith("/vehicle_attitude"):
            wanted[name] = "attitude"
    if set(wanted.values()) != {"position", "attitude"}:
        raise SystemExit(f"{bag} has no vehicle_local_position and vehicle_attitude topics")
    files = {
        "position": open(prefix + "_position.csv", "w", newline=""),
        "attitude": open(prefix + "_attitude.csv", "w", newline=""),
    }
    writers = {kind: csv.writer(file) for kind, file in files.items()}
    writers["position"].writerow(["time", "receive_time", "x", "y", "z", "vx", "vy", "vz", "heading"])
    writers["attitude"].writerow(["time", "receive_time", "qw", "qx", "qy", "qz"])
    counts = {"position": 0, "attitude": 0}
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(wanted)))
    while reader.has_next():
        topic, data, receive_ns = reader.read_next()
        msg = deserialize_message(data, get_message(types[topic]))
        micros = getattr(msg, "timestamp_sample", 0) or msg.timestamp
        head = [f"{micros * 1e-6:.6f}", f"{receive_ns * 1e-9:.6f}"]
        kind = wanted[topic]
        if kind == "position":
            writers[kind].writerow(head + [msg.x, msg.y, msg.z, msg.vx, msg.vy, msg.vz, msg.heading])
        else:
            writers[kind].writerow(head + [msg.q[0], msg.q[1], msg.q[2], msg.q[3]])
        counts[kind] += 1
    for file in files.values():
        file.close()
    print(f"motion: {counts['position']} positions, {counts['attitude']} attitudes -> {prefix}_position.csv, {prefix}_attitude.csv")


def autocorrelation(values, lag):
    """Correlation between the values and the values `lag` samples later."""
    if len(values) <= lag + 1:
        return math.nan
    mean = statistics.fmean(values)
    variance = sum((v - mean) ** 2 for v in values)
    if variance == 0.0:
        return math.nan
    return sum((a - mean) * (b - mean) for a, b in zip(values, values[lag:])) / variance


def percentile(values, fraction):
    ordered = sorted(values)
    return ordered[min(len(ordered) - 1, int(fraction * len(ordered)))]


def finite_mean(values):
    finite = [v for v in values if math.isfinite(v)]
    return statistics.fmean(finite) if finite else math.nan


def pair_statistics(rows, requests, distance):
    """Statistics of the ranges of one pair of modules.

    `requests` is the number of requests to the pair in the recording, from
    the request identifiers.
    """
    stamps = [r["stamp"] for r in rows]
    ranges = [r["range"] for r in rows]
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    latency_ms = [(r["receive_stamp"] - r["stamp"]) * 1e3 for r in rows]
    duration = stamps[-1] - stamps[0]

    median = statistics.median(ranges)
    robust_sigma = 1.4826 * statistics.median(abs(v - median) for v in ranges)
    outliers = [v - median for v in ranges if abs(v - median) > OUTLIER_SIGMAS * robust_sigma]
    mean = statistics.fmean(ranges)
    offsets = [r["clock_offset_ppm"] for r in rows]

    return {
        "n": len(rows),
        "requests": requests,
        "success_rate": len(rows) / requests if requests else math.nan,
        "duration_s": duration,
        "rate_hz": len(gaps) / duration if duration > 0 else math.nan,
        "mean_m": mean,
        "mean_error_m": mean - distance if distance is not None else math.nan,
        "median_m": median,
        "std_m": statistics.stdev(ranges) if len(ranges) > 1 else math.nan,
        "robust_std_m": robust_sigma,
        "outlier_fraction": len(outliers) / len(ranges),
        "largest_outlier_m": max(outliers, key=abs) if outliers else 0.0,
        "autocorrelation_lag1": autocorrelation(ranges, 1),
        "autocorrelation_lag20": autocorrelation(ranges, 20),
        "gaps_over_0.25s": sum(g > 0.25 for g in gaps),
        "gaps_over_0.5s": sum(g > 0.5 for g in gaps),
        "gaps_over_2s": sum(g > 2.0 for g in gaps),
        "largest_gap_s": max(gaps) if gaps else math.nan,
        "stamps_not_increasing": sum(g <= 0.0 for g in gaps),
        "latency_median_ms": statistics.median(latency_ms),
        "latency_p95_ms": percentile(latency_ms, 0.95),
        "latency_max_ms": max(latency_ms),
        "device_time_fraction": statistics.fmean(r["device_time"] for r in rows),
        "clock_offset_mean_ppm": statistics.fmean(offsets),
        "clock_offset_std_ppm": statistics.stdev(offsets) if len(offsets) > 1 else math.nan,
        "rx_power_mean_dbm": finite_mean(r["rx_power"] for r in rows),
        "first_path_power_mean_dbm": finite_mean(r["first_path_power"] for r in rows),
    }


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter
    )
    parser.add_argument("bag", help="directory of the rosbag2 recording")
    parser.add_argument("--topic", default="/uwb/range_detail")
    parser.add_argument("--output", help="CSV file of the ranges (default: <bag>.csv)")
    parser.add_argument("--distance", type=float, help="true distance of the recording [m]")
    parser.add_argument("--label", default="", help="text that describes the test condition")
    parser.add_argument("--summary", help="CSV file that gets one line for each pair of modules")
    parser.add_argument(
        "--start", type=float, help="start of the selection [s from the first range]"
    )
    parser.add_argument("--end", type=float, help="end of the selection [s from the first range]")
    parser.add_argument(
        "--motion",
        action="store_true",
        help="write also the position and the attitude of the vehicle from the "
        "autopilot topics of the bag, for flight_analysis.py",
    )
    args = parser.parse_args()
    bag = args.bag.rstrip("/")
    output = args.output or bag + ".csv"

    if args.motion:
        write_motion(bag, bag)

    rows = []
    first = None
    with open(output, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(FIELDS)
        for msg in read_ranges(bag, args.topic):
            row = {name: getattr(msg, name, None) for name in FIELDS}
            row["stamp"] = seconds(msg.header.stamp)
            row["receive_stamp"] = seconds(msg.receive_stamp)
            row["device_time"] = int(msg.device_time)
            row["double_sided"] = int(msg.double_sided)
            if first is None:
                first = row["receive_stamp"]
            elapsed = row["receive_stamp"] - first
            if (args.start is not None and elapsed < args.start) or (
                args.end is not None and elapsed > args.end
            ):
                continue
            rows.append(row)
            line = dict(row, stamp=f"{row['stamp']:.6f}", receive_stamp=f"{row['receive_stamp']:.6f}")
            writer.writerow([line[name] for name in FIELDS])

    if first is None:
        print(f"no message on {args.topic}", file=sys.stderr)
        return 1
    utc = datetime.datetime.fromtimestamp(first, datetime.timezone.utc)
    print(f"first range of the recording: {first:.3f} ({utc.isoformat(timespec='seconds')})")
    if not rows:
        print("no range in the selection", file=sys.stderr)
        return 1
    print(f"{len(rows)} ranges -> {output}")

    # The node gives each request the next identifier and goes through the
    # pairs in turn, thus each pair gets an equal part of the identifiers.
    pairs = {}
    for row in rows:
        pairs.setdefault((row["initiator_address"], row["responder_address"]), []).append(row)
    identifiers = [r["request_id"] for r in rows]
    requests = (max(identifiers) - min(identifiers) + 1) / len(pairs)

    summary = []
    for (initiator, responder), pair_rows in sorted(pairs.items()):
        stats = pair_statistics(pair_rows, requests, args.distance)
        head = {
            "bag": os.path.basename(bag),
            "label": args.label,
            "pair": f"0x{initiator:02X}-0x{responder:02X}",
            "distance_m": args.distance if args.distance is not None else math.nan,
        }
        summary.append({**head, **stats})
        print(f"\npair {head['pair']}  {args.label}")
        for name, value in stats.items():
            text = f"{value:.4f}" if isinstance(value, float) else str(value)
            print(f"  {name:28s} {text}")

    if args.summary:
        new = not os.path.exists(args.summary)
        with open(args.summary, "a", newline="") as file:
            writer = csv.DictWriter(file, fieldnames=list(summary[0]))
            if new:
                writer.writeheader()
            writer.writerows(summary)
        print(f"\n{len(summary)} line(s) added to {args.summary}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
