#!/usr/bin/env bash
# record_gazebo_video.sh  Record a Gazebo run to an MP4 video.
#
#   ros2 run eduarm_bringup record_gazebo_video.sh [output.mp4] [demo|hanoi]
#
#   demo  (default) demo_trajectory.py in worlds/eduarm_record.sdf
#         -> 05_Media/videos/gazebo_demo.mp4, about 2 minutes
#   hanoi hanoi_task.py (Tower of Hanoi) in worlds/eduarm_hanoi.sdf (hanoi.launch.py)
#         -> 05_Media/videos/gazebo_hanoi.mp4, about 4 minutes
#   An empty first argument ("") keeps the default output.
#
# Starts the simulation headless (no windows); the world's fixed camera records
# through the CameraVideoRecorder system (/camera/record_video). Then it runs the
# task, stops recording and shuts the simulation down. Frames are taken at sim
# time, so the video plays at real speed. Stop any running simulation first.
set -eo pipefail
here="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
repo_videos="$here/../../../../../05_Media/videos"
task="${2:-demo}"
case "$task" in
  demo)  launch=(sim.launch.py world:="$(ros2 pkg prefix eduarm_bringup)/share/eduarm_bringup/worlds/eduarm_record.sdf")
         runner=demo_trajectory.py ;;
  hanoi) launch=(hanoi.launch.py); runner=hanoi_task.py ;;
  *) echo "Unknown task '$task' (demo or hanoi)" >&2; exit 1 ;;
esac
out="$(realpath -m "${1:-$repo_videos/gazebo_$task.mp4}")"
mkdir -p "$(dirname "$out")"
log=/tmp/eduarm_record_sim.log
svc=/camera/record_video

# Another simulation in the same Gazebo partition would share the world's topics and
# services (a different GZ_PARTITION is fine).
if timeout 10 gz service -l 2>/dev/null | grep -q "^/world/"; then
  echo "A Gazebo simulation is already running (GZ_PARTITION='${GZ_PARTITION:-}'): stop it first." >&2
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
setsid ros2 launch eduarm_bringup "${launch[@]}" gui:=false rviz:=false > "$log" 2>&1 &
sim=$!                                     # its own process group: stop only what it started
cleanup() {
  kill -INT -- -$sim 2>/dev/null || true
  sleep 5
  kill -KILL -- -$sim 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 30); do
  sleep 2
  timeout 10 gz service -l 2>/dev/null | grep -q "^$svc\$" && break
done
timeout 10 gz service -l 2>/dev/null | grep -q "^$svc\$" || { echo "No camera service: see $log" >&2; exit 1; }
sleep 12                                   # spawn + controllers (about 10 s)

tmp=/tmp/eduarm_gazebo_$task.mp4            # written in Linux, copied at the end
rm -f "$tmp"
echo "Recording ..."
record "start: true, format: \"mp4\", save_filename: \"$tmp\""
sleep 2
ros2 run eduarm_bringup "$runner"
sleep 2
record "stop: true"
for _ in $(seq 1 30); do sleep 1; [ -s "$tmp" ] && break; done
[ -s "$tmp" ] || { echo "No video was written" >&2; exit 1; }
sleep 2                                    # let the encoder finish the file
cp "$tmp" "$out"
echo "Done: $out ($(du -h "$out" | cut -f1))"
