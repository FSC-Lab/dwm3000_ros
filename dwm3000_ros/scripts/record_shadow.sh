#!/bin/bash
# Records a shadow flight: the ranges and the topics of the autopilot, on the
# computer of the vehicle. Before the recording, the script examines the
# inputs. It does not record if a necessary check fails.
#
# usage: record_shadow.sh <name> [options]
#   --config FILE     parameter file of the driver (default: one tag on each
#                     vehicle, follower_initiator.yaml)
#   --ports "A B"     serial ports of the modules (default: those of the file)
#   --no-driver       do not start the driver; a different launch started it
#   --prefix P        prefix of the autopilot topics (default: /fmu)
#   --dir D           directory for the recordings (default: ~/uwb_data/<date>)
#   --extra "T1 T2"   more topics to record
#   --checks-only     examine the inputs and stop
#   --force           record also if a necessary check fails
#
# Stop the recording with Ctrl-C. docs/shadow_flight.md gives the procedure.

set -u
NAME=""
CONFIG=""
PORTS=""
DRIVER=1
PREFIX=/fmu
DIR=""
EXTRA=""
CHECKS_ONLY=0
FORCE=0
while [ $# -gt 0 ]; do
  case "$1" in
    --config) CONFIG=$2; shift 2 ;;
    --ports) PORTS=$2; shift 2 ;;
    --no-driver) DRIVER=0; shift ;;
    --prefix) PREFIX=$2; shift 2 ;;
    --dir) DIR=$2; shift 2 ;;
    --extra) EXTRA=$2; shift 2 ;;
    --checks-only) CHECKS_ONLY=1; shift ;;
    --force) FORCE=1; shift ;;
    -h | --help) sed -n '2,19p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    -*) echo "unknown option $1" >&2; exit 2 ;;
    *) NAME=$1; shift ;;
  esac
done
if [ -z "$NAME" ]; then
  echo "usage: record_shadow.sh <name> [options]; --help gives the options" >&2
  exit 2
fi
SHARE=$(ros2 pkg prefix dwm3000_ros 2>/dev/null)/share/dwm3000_ros
if [ ! -d "$SHARE" ]; then
  echo "dwm3000_ros is not in the environment: source the workspace first" >&2
  exit 2
fi
[ -n "$CONFIG" ] || CONFIG=$SHARE/config/follower_initiator.yaml
[ -n "$DIR" ] || DIR=~/uwb_data/$(date +%F)
OUT=$DIR/$NAME
if [ -e "$OUT" ]; then
  echo "$OUT exists: use a different name" >&2
  exit 2
fi
mkdir -p "$OUT" || exit 2

FAILED=0
ok() { echo "  ok       $*"; }
note() { echo "  NOTE     $*"; echo "note: $*" >> "$OUT/checks.txt"; }
fail() { echo "  FAILED   $*"; echo "failed: $*" >> "$OUT/checks.txt"; FAILED=1; }

clock() {
  {
    echo "== $1"
    date --utc +"%s.%N  %F %T UTC"
    command -v chronyc > /dev/null && chronyc tracking 2>&1
  } >> "$OUT/clock.txt"
}

# Rate of a topic [Hz] from some seconds of messages; 0 if there is none.
rate_of() {
  timeout "${2:-6}" ros2 topic hz "$1" 2> /dev/null |
    awk '/average rate/ {r = $3} END {printf "%.0f\n", r + 0}'
}

# True if the topic gives a message in some seconds.
has_messages() {
  timeout "${2:-6}" ros2 topic echo "$1" --once > /dev/null 2>&1
}

# Median of (timestamp of the message minus the clock at its arrival) [ms].
time_difference() {
  timeout 10 python3 - "$1" << 'PYTHON' 2> /dev/null
import statistics
import sys
import time

import rclpy
from px4_msgs.msg import SensorCombined
from rclpy.qos import qos_profile_sensor_data

rclpy.init()
node = rclpy.create_node("time_check")
differences = []
node.create_subscription(
    SensorCombined,
    sys.argv[1],
    lambda m: differences.append(m.timestamp / 1e3 - time.time() * 1e3),
    qos_profile_sensor_data,
)
end = time.time() + 5
while len(differences) < 100 and time.time() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
if differences:
    print(round(statistics.median(differences)))
PYTHON
}

DRIVER_PID=""
BAG_PID=""
# Stops a program: SIGINT, and SIGTERM if it is still there after 10 s.
end_process() {
  [ -n "$1" ] || return 0
  kill -INT "$1" 2> /dev/null
  for _ in $(seq 100); do
    kill -0 "$1" 2> /dev/null || break
    sleep 0.1
  done
  kill -TERM "$1" 2> /dev/null
  wait "$1" 2> /dev/null
}

stop() {
  trap - INT TERM
  end_process "$BAG_PID"
  end_process "$DRIVER_PID"
  clock end
}
trap 'stop; exit 1' INT TERM

clock start
{
  echo "dwm3000_ros: $(git -C "$(dirname "$(readlink -f "$0")")" rev-parse --short HEAD 2> /dev/null || echo 'commit not known')"
  echo "configuration: $CONFIG"
  echo "host: $(hostname), ROS $ROS_DISTRO"
} > "$OUT/versions.txt"

if [ $DRIVER = 1 ]; then
  ARGS=(--ros-args --params-file "$CONFIG")
  if [ -n "$PORTS" ]; then
    LIST=$(printf "'%s', " $PORTS)
    ARGS+=(-p "ports:=[${LIST%, }]")
  fi
  # A program that a script starts in the background ignores SIGINT;
  # `env` gives it the default reaction again.
  env --default-signal=INT "$(ros2 pkg prefix dwm3000_ros)/lib/dwm3000_ros/dwm3000_node" \
    "${ARGS[@]}" > "$OUT/node.log" 2>&1 &
  DRIVER_PID=$!
  sleep 3
fi

echo "checks:"
# 1. The ranges.
RATE=$(rate_of /uwb/range)
if [ "$RATE" -ge 15 ]; then
  ok "ranges at $RATE Hz"
elif [ "$RATE" -gt 0 ]; then
  note "ranges at only $RATE Hz (20 Hz with the vehicle near the ground module)"
else
  fail "no ranges on /uwb/range; see $OUT/node.log and /diagnostics"
fi

# 2. The topics of the autopilot. The estimator cannot run without the first
#    group.
RATE=$(rate_of "$PREFIX/out/sensor_combined")
if [ "$RATE" -gt 0 ]; then
  ok "$PREFIX/out/sensor_combined at $RATE Hz"
  echo "sensor_combined rate: $RATE Hz" >> "$OUT/checks.txt"
  [ "$RATE" -ge 100 ] || note "sensor_combined at $RATE Hz; the estimator needs 100 Hz or more"
else
  fail "no messages on $PREFIX/out/sensor_combined"
fi
for TOPIC in vehicle_attitude vehicle_local_position; do
  if has_messages "$PREFIX/out/$TOPIC"; then
    ok "$PREFIX/out/$TOPIC has messages"
  else
    fail "no messages on $PREFIX/out/$TOPIC"
  fi
done
GPS=0
for TOPIC in sensor_gps vehicle_gps_position; do
  has_messages "$PREFIX/out/$TOPIC" 4 && GPS=1 && ok "$PREFIX/out/$TOPIC has messages"
done
[ $GPS = 1 ] || fail "no GNSS topic ($PREFIX/out/sensor_gps or vehicle_gps_position)"
for TOPIC in vehicle_magnetometer timesync_status vehicle_status vehicle_control_mode; do
  if has_messages "$PREFIX/out/$TOPIC"; then
    ok "$PREFIX/out/$TOPIC has messages"
  elif [ "$TOPIC" = vehicle_magnetometer ]; then
    note "no $PREFIX/out/vehicle_magnetometer: the estimator must use the attitude for the heading"
  else
    note "no messages on $PREFIX/out/$TOPIC"
  fi
done

# 3. The time of the autopilot topics must be the clock of this computer.
DIFF=$(time_difference "$PREFIX/out/sensor_combined")
if [[ "$DIFF" =~ ^-?[0-9]+$ ]]; then
  echo "sensor_combined.timestamp minus the clock at the arrival: $DIFF ms" >> "$OUT/checks.txt"
  if [ "${DIFF#-}" -lt 100 ]; then
    ok "time of the autopilot topics is the clock of this computer (timestamp minus arrival: $DIFF ms)"
  else
    note "time of the autopilot topics is NOT the clock of this computer (difference $DIFF ms). Set UXRCE_DDS_SYNCT on. The offline run can correct the time from timesync_status; a live estimator cannot run"
  fi
else
  note "the time of the autopilot topics was not examined (no message, or px4_msgs is not in the Python environment)"
fi

# 4. No program must send commands to the autopilot.
for TOPIC in $(ros2 topic list 2> /dev/null | grep "^$PREFIX/in/"); do
  COUNT=$(ros2 topic info "$TOPIC" 2> /dev/null | awk '/Publisher count/ {print $3}')
  [ "${COUNT:-0}" = 0 ] || fail "$COUNT publisher(s) on $TOPIC: a program sends commands to the autopilot"
done
[ $FAILED = 1 ] || ok "no publisher on $PREFIX/in"

if [ $FAILED = 1 ] && [ $FORCE = 0 ]; then
  echo "a necessary check failed: no recording. --force records in spite of it."
  stop
  exit 1
fi
if [ $CHECKS_ONLY = 1 ]; then
  stop
  exit $FAILED
fi

ros2 param dump /dwm3000 > "$OUT/params.yaml" 2>&1
TOPICS="/uwb/range /uwb/range_detail /diagnostics $EXTRA"
for TOPIC in sensor_combined vehicle_attitude vehicle_magnetometer vehicle_gps_position \
  sensor_gps vehicle_local_position vehicle_status timesync_status vehicle_control_mode; do
  TOPICS="$TOPICS $PREFIX/out/$TOPIC"
done
# MCAP if this installation has it; if not, the default storage.
STORAGE=""
ros2 bag record --help 2> /dev/null | grep -q mcap && STORAGE="-s mcap"
# shellcheck disable=SC2086
env --default-signal=INT ros2 bag record $STORAGE -o "$OUT/bag" $TOPICS > "$OUT/bag.log" 2>&1 &
BAG_PID=$!
echo "recording in $OUT/bag; stop with Ctrl-C"
summary() {
  ros2 bag info "$OUT/bag" 2> /dev/null | grep -E "Duration|Topic:" |
    sed "s/ | Type.*| Count/ | Count/; s/ | Serialization.*//"
}
trap 'echo; stop; summary; echo "saved in $OUT"; exit 0' INT TERM
wait "$BAG_PID"
# The recorder stopped without a signal to this script.
echo "the recorder stopped; see $OUT/bag.log" >&2
BAG_PID=""
stop
exit 1
