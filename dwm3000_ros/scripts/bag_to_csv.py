#!/usr/bin/env python3
"""Writes the ranges of a rosbag2 recording to a CSV file.

The script reads the dwm3000_msgs/msg/RangeDetail messages of one topic and
writes one line for each range. It also prints a summary: number of ranges,
rate, largest gap, and mean and standard deviation of the range.

Example:
    ros2 run dwm3000_ros bag_to_csv.py my_bag --topic /uwb/range_detail
"""

import argparse
import csv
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


def main():
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("bag", help="directory of the rosbag2 recording")
    parser.add_argument("--topic", default="/uwb/range_detail")
    parser.add_argument("--output", help="CSV file (default: <bag>.csv)")
    args = parser.parse_args()
    output = args.output or args.bag.rstrip("/") + ".csv"

    stamps = []
    ranges = []
    with open(output, "w", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(FIELDS)
        for msg in read_ranges(args.bag, args.topic):
            row = {name: getattr(msg, name, None) for name in FIELDS}
            row["stamp"] = f"{seconds(msg.header.stamp):.6f}"
            row["receive_stamp"] = f"{seconds(msg.receive_stamp):.6f}"
            row["device_time"] = int(msg.device_time)
            row["double_sided"] = int(msg.double_sided)
            writer.writerow([row[name] for name in FIELDS])
            stamps.append(seconds(msg.header.stamp))
            ranges.append(msg.range)

    if not ranges:
        print(f"no message on {args.topic}", file=sys.stderr)
        return 1
    duration = max(stamps) - min(stamps)
    gaps = [b - a for a, b in zip(stamps, stamps[1:])]
    print(f"{len(ranges)} ranges in {duration:.1f} s -> {output}")
    if gaps:
        print(f"rate {len(gaps) / duration:.1f} Hz, largest gap {max(gaps):.3f} s")
        print(f"gaps longer than 0.5 s: {sum(g > 0.5 for g in gaps)}")
        print(
            f"range: mean {statistics.fmean(ranges):.3f} m, "
            f"standard deviation {statistics.stdev(ranges):.3f} m, "
            f"minimum {min(ranges):.3f} m, maximum {max(ranges):.3f} m"
        )
    return 0


if __name__ == "__main__":
    sys.exit(main())
