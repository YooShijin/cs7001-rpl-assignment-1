#!/bin/bash
# Bring the simulation up and check it is actually working, before you blame your code.
#
# Run INSIDE the container:
#   docker exec -it ros2-humble-tb3 bash
#   /home/ros/ws/cs7001-rpl-assignment-1/test/test_live.sh
#
# The detection check is the one that matters: if the plates render blank, every topic
# still appears at the right rate and the filter never corrects. So this asserts on ids
# actually decoded, not on topics existing.
# No `set -u`: ROS's setup.bash reads unbound variables.

HERE=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
# Derived from this script's location: the repo is bind-mounted and builds in place,
# not in $HOME/ws.
WS="${WS_OVERRIDE:-$(cd "$HERE/.." && pwd)}"

fail=0
ok()  { printf "  ok    %s\n" "$1"; }
bad() { printf "  FAIL  %s\n" "$1"; fail=1; }

source /opt/ros/humble/setup.bash
[ -f "$WS/install/setup.bash" ] && source "$WS/install/setup.bash" || {
  echo "  no workspace at $WS/install -- build first:"
  echo "    cd $WS && colcon build --symlink-install && source install/setup.bash"
  exit 1; }

# Isolate from anything else on the network.
export ROS_DOMAIN_ID=77
export ROS_LOCALHOST_ONLY=1
export TURTLEBOT3_MODEL=burger

cleanup() {
  for pat in "ros2 launch ekf_assignment" gzserver gzclient ekf_node ekf_viz_node \
             aruco_detector_node noisy_odom_node gt_pose_node robot_state_publisher; do
    for p in $(pgrep -f "$pat" 2>/dev/null); do kill -TERM "$p" 2>/dev/null; done
  done
  sleep 4
  for pat in gzserver gzclient; do
    for p in $(pgrep -f "$pat" 2>/dev/null); do kill -9 "$p" 2>/dev/null; done
  done
}
trap cleanup EXIT

echo "== launching (headless: no GUI under software rendering for a test) =="
setsid ros2 launch ekf_assignment ekf_demo.launch.py gui:=false rviz:=false \
  > /tmp/live_test.log 2>&1 < /dev/null &

for i in $(seq 1 40); do
  sleep 4
  n=$(timeout 8 ros2 topic list 2>/dev/null | grep -c '^/diag/')
  [ "$n" -ge 8 ] && break
done
sleep 8
echo "  /diag topics advertised: $n of 8"
[ "$n" -ge 8 ] && ok "stack came up" || bad "stack did not come up -- see /tmp/live_test.log"

echo
echo "== 1. /clock is advancing (gazebo_ros_init) =="
t0=$(timeout 10 ros2 topic echo /clock --once 2>/dev/null | grep -m1 "sec:" | tr -dc 0-9)
sleep 4
t1=$(timeout 10 ros2 topic echo /clock --once 2>/dev/null | grep -m1 "sec:" | tr -dc 0-9)
if [ -n "$t0" ] && [ -n "$t1" ] && [ "$t1" -gt "$t0" ]; then
  ok "/clock advancing ($t0 -> $t1)"
else
  bad "/clock not advancing ('$t0' -> '$t1') -- sim paused or gazebo_ros_init missing"
fi

echo
echo "== 2. THE critical check: are markers actually being detected? =="
# If the OGRE materials failed, plates are blank white and this is the only test that
# notices. Requires real decoded ids, and requires them to be ids we placed.
python3 - <<'PY'
import sys, time, rclpy
from rclpy.node import Node
from landmark_msgs.msg import LandmarkArray

class L(Node):
    def __init__(self):
        super().__init__("marker_probe")
        self.ids = set(); self.msgs = 0
        self.create_subscription(LandmarkArray, "/landmarks", self.cb, 20)
    def cb(self, m):
        self.msgs += 1
        self.ids |= {int(x.id) for x in m.landmarks}

rclpy.init(); n = L()
end = time.time() + 40.0          # wall clock: spin_once returns early when queued
while time.time() < end:
    rclpy.spin_once(n, timeout_sec=0.2)
print(f"  /landmarks messages: {n.msgs}")
print(f"  distinct ids decoded from the spawn pose: {sorted(n.ids)}")
rclpy.shutdown()
if n.msgs == 0:
    print("  FAIL  no /landmarks messages at all -- detector not running")
    sys.exit(1)
if not n.ids:
    print("  FAIL  detector running but decoded ZERO ids.")
    print("        The overwhelmingly likely cause is the OGRE materials: if the plates")
    print("        render blank white the geometry is still right, so nothing else")
    print("        complains. Check GAZEBO_RESOURCE_PATH is exported and that")
    print("        models/aruco_marker_*/materials/scripts/*.material are installed.")
    sys.exit(1)
if not n.ids <= set(range(20)):
    print(f"  FAIL  decoded ids outside 0..19: {sorted(n.ids - set(range(20)))}")
    print("        Something in the scene is being misread as a marker -- most likely")
    print("        brick walls, i.e. flatten_brick() did not match this house format.")
    sys.exit(1)
print(f"  ok    {len(n.ids)} real marker id(s) decoded, none spurious")
PY
[ $? -ne 0 ] && bad "marker detection broken -- this blocks the whole assignment" \
             || ok "markers detected"

echo
echo "== 3. ground truth is flowing (p3d -> gt_pose_node) =="
gt=$(timeout 15 ros2 topic hz /ground_truth/pose --window 5 2>/dev/null \
     | grep -m1 "average rate" | awk '{printf "%.1f", $3}')
[ -n "$gt" ] && ok "/ground_truth/pose at ${gt} Hz" \
             || bad "/ground_truth/pose silent -- is libgazebo_ros_p3d.so loaded?"

echo
if [ $fail -eq 0 ]; then echo "PASS: the simulation is working"
else echo "FAIL: see above; launch log at /tmp/live_test.log"; fi
exit $fail
