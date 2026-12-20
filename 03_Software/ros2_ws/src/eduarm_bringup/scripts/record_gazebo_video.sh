#!/usr/bin/env bash
# record_gazebo_video.sh  Record the Gazebo demo (demo_trajectory.py) to an MP4 video.
#
#   ros2 run eduarm_bringup record_gazebo_video.sh [output.mp4]
#
# Default output: 05_Media/videos/gazebo_demo.mp4 in the repository.
# Starts sim.launch.py headless (no windows) in worlds/eduarm_record.sdf, whose
# fixed camera records through the CameraVideoRecorder system
# (/camera/record_video). Then it runs the demo trajectory, stops recording and
# shuts the simulation down. Frames are taken at sim time, so the video plays at
# real speed. Takes about 2 minutes. Stop any running simulation first.
set -eo pipefail
here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
repo_videos="$here/../../../../../05_Media/videos"
out="$(realpath -m "${1:-$repo_videos/gazebo_demo.mp4}")"
mkdir -p "$(dirname "$out")"
world="$(ros2 pkg prefix eduarm_bringup)/share/eduarm_bringup/worlds/eduarm_record.sdf"
log=/tmp/eduarm_record_sim.log
svc=/camera/record_video

if pgrep -f "[g]z sim" > /dev/null; then
  echo "A Gazebo simulation is already running: stop it first." >&2
  exit 1
fi

record() {   # record '<request>'
  timeout 20 gz service -s $svc --reqtype gz.msgs.VideoRecord --reptype gz.msgs.Boolean \
    --timeout 10000 --req "$1"
}

echo "Starting the simulation headless (log: $log) ..."
# Gazebo encodes into a temporary file in its CURRENT folder and then moves it to
# save_filename; that move fails from a Windows folder (/mnt/c) to /tmp.
cd /tmp
ros2 launch eduarm_bringup sim.launch.py gui:=false rviz:=false world:="$world" > "$log" 2>&1 &
sim=$!
cleanup() {
  kill -INT $sim 2>/dev/null || true
  sleep 5
  pkill -f "[g]z sim" || true
}
trap cleanup EXIT

for _ in $(seq 1 30); do
  sleep 2
  timeout 10 gz service -l 2>/dev/null | grep -q "^$svc\$" && break
done
timeout 10 gz service -l 2>/dev/null | grep -q "^$svc\$" || { echo "No camera service: see $log" >&2; exit 1; }
sleep 12                                   # spawn + controllers (about 10 s)

tmp=/tmp/eduarm_gazebo_demo.mp4            # written in Linux, copied at the end
rm -f "$tmp"
echo "Recording ..."
record "start: true, format: \"mp4\", save_filename: \"$tmp\""
sleep 2
ros2 run eduarm_bringup demo_trajectory.py
sleep 2
record "stop: true"
for _ in $(seq 1 30); do sleep 1; [ -s "$tmp" ] && break; done
[ -s "$tmp" ] || { echo "No video was written" >&2; exit 1; }
sleep 2                                    # let the encoder finish the file
cp "$tmp" "$out"
echo "Done: $out ($(du -h "$out" | cut -f1))"
