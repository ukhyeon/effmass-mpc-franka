#!/bin/bash
# Design memo (public repo, 2026-12)
# Role: rehearsal of step 4 (cut while moving) on fake hardware.
# In/out: -> fake-hardware run, result folder.
# Why: checks the cut handling without the robot.
# Rehearsal of real step 4 (④ cut while moving) on FAKE hardware (2026-11-19). Host script. Copy of run_fake_step3.sh.
#   run_fake_step4.sh A|B [max s]   -> replay the slow record and stop sending after CSV row 31 (A) or 69 (B)
#   Order (2026-11-19 user decision): B first (slower), then A.
#   Cut rows must match CUT_A/CUT_B in run/run_real_step3.sh.
#   Analysis: python3 -I run/analyze_step4.py <result dir> --debug-only
# Same order as run/run_real_step3.sh --execute 3 (that script is not changed or called):
#   bag record -> franka.launch.py -> spawner once -> target_source.py replay (slow approach, arrival check, replay,
#   hold end, slow return) -> stop sending (bridge holds after 0.1 s) -> 3 s -> INT launch -> stop bag.
# Differences from the real run (only here):
#   use_fake_hardware:=true, robot_ip:=127.0.0.1 (no robot), use_robot_time: false (fake hardware has no robot_time),
#   debug_publish_every_n: 1 (fake hardware has no robot_state; the 1 ms command is analysed from debug),
#   ROS_DOMAIN_ID=31, aborts if <ROBOT_IP> answers ping, no "시작" prompt, no realtime-kernel/ping-robot checks.
set -u
VSCALE=0.12; AMAX=4.0; JMAX=4000.0; GEN=ruckig
CSVNAME=slowc_acc10_m1b_AB_uni_s0.csv
CUT=${1:-}; DUR=${2:-60}
case $CUT in A) ROW=31;; B) ROW=69;; *) echo "usage: run_fake_step4.sh A|B [max s]"; exit 1;; esac
C=franka_ros2; NS=/NS_1; WS=$HOME/franka_ws
HERE=$WS/run          # target_source.py is copied from here (read only)
BRIDGE_CFG=$WS/franka_ros2/fr3_mpc_bridge/config/mpc_fake_controllers.yaml
CSV_DIR=$WS/controller_dev/jtc/mpc_traj_export/real_prep1/export_mpc_cmd/slowc_acc10
RUN=$(date +%Y%m%d_%H%M%S)_fake_step4_cut${CUT}_${GEN}
HOST_OUT=$WS/franka_ros2/_real_results_fake/$RUN; OUT=/ros2_ws/src/_real_results_fake/$RUN
SRC='source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash;'
EXEC="docker exec -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=31 $C bash -c"
CTRL=mpc_target_controller
BAG_TOPICS="$NS/$CTRL/debug $NS/$CTRL/target $NS/franka/joint_states $NS/joint_states /rosout"
overrides() {
  echo "command_mode: position"
  echo "use_robot_time: false"
  echo "target_timeout: 0.1"
  echo "debug_publish_every_n: 1"
  echo "trajectory_generator: $GEN"
  echo "position_velocity_scale: $VSCALE"
  echo "position_max_acceleration: $AMAX"
  echo "position_max_jerk: $JMAX"
  echo "ruckig_max_acceleration: $AMAX"
  echo "ruckig_max_jerk: $JMAX"
  echo "ruckig_lookahead: 4"
}
ts() { date +%H:%M:%S.%N | cut -c1-12; }
log() { echo "[$(ts)] $*" | tee -a "$HOST_OUT/run.log"; }
leftover() { docker exec $C bash -c 'ps -eo pid,args | grep -v "bash -c" | grep -E "[r]os2|[s]pawner|[r]os2_control_node|[r]obot_state_publisher|[j]oint_state_publisher"' || true; }

if ping -c 2 -W 1 "${ROBOT_IP:?set ROBOT_IP=<ROBOT_IP>}" >/dev/null 2>&1; then echo "<ROBOT_IP> answers ping -> abort (fake rehearsal only)"; exit 99; fi
docker ps --format '{{.Names}}' | grep -qx $C || { echo "container $C is not running"; exit 3; }
L=$(leftover); if [ -n "$L" ]; then echo "ros2 processes left in the container -> abort"; echo "$L"; exit 3; fi
[ -e "$HOST_OUT" ] && { echo "exists: $HOST_OUT"; exit 2; }
mkdir -p "$HOST_OUT"
cp "$BRIDGE_CFG" "$HOST_OUT/controllers.yaml"
overrides | while IFS= read -r line; do
  key=${line%%:*}
  if grep -qE "^      $key:" "$HOST_OUT/controllers.yaml"; then sed -i "s|^      $key:.*|      $line|" "$HOST_OUT/controllers.yaml"
  else echo "      $line" >> "$HOST_OUT/controllers.yaml"; fi
done
cp "$HERE/target_source.py" "$HOST_OUT/"; cp "$CSV_DIR/$CSVNAME" "$HOST_OUT/"
log "fake rehearsal step 4, cut $CUT (CSV row $ROW), generator $GEN, max $DUR s"
log "overrides: $(overrides | tr '\n' ';')"
$EXEC "$SRC timeout --signal=INT --kill-after=10 $((DUR + 30)) ros2 bag record -o $OUT/bag $BAG_TOPICS > $OUT/bag.log 2>&1" &
BAG_PID=$!
sleep 3
log "launch (fake hardware)"
$EXEC "$SRC timeout --signal=INT --kill-after=15 $DUR ros2 launch franka_bringup franka.launch.py \
  robot_type:=fr3 robot_ip:=127.0.0.1 namespace:=${NS#/} use_fake_hardware:=true load_gripper:=false \
  controllers_yaml:=$OUT/controllers.yaml > $OUT/launch.log 2>&1; echo exit=\$? >> $OUT/launch.log" &
LAUNCH_PID=$!
sleep 12
log "spawner (once)"
if $EXEC "$SRC ros2 run controller_manager spawner $CTRL -c $NS/controller_manager --controller-manager-timeout 30 >> $OUT/spawner.log 2>&1"; then
  log "controller active"
  $EXEC "$SRC cd $OUT && python3 target_source.py replay --ns $NS --out $OUT --csv $OUT/$CSVNAME --cut-at $ROW --budget $((DUR - 20)) > $OUT/target.log 2>&1"
  log "target sending ended: $(tail -2 "$HOST_OUT/target.log" | tr '\n' ' ')"
  sleep 5
else
  log "spawner failed (see spawner.log)"
fi
log "INT launch"
docker exec $C bash -c "pkill -INT -f '^[^ ]*python3 [^ ]*/ros2 launch franka_bringup franka.launch.py'" 2>/dev/null
wait $LAUNCH_PID
log "launch ended ($(tail -1 "$HOST_OUT/launch.log"))"
sleep 2
docker exec $C bash -c 'pkill -INT -f "^[^ ]*python3 [^ ]*/ros2 bag record"'; wait $BAG_PID 2>/dev/null
$EXEC "$SRC ros2 daemon stop" >/dev/null 2>&1
L=$(leftover); if [ -n "$L" ]; then log "left over:"; echo "$L" | tee -a "$HOST_OUT/run.log"; else log "no processes left"; fi
if ping -c 2 -W 1 "${ROBOT_IP:?set ROBOT_IP=<ROBOT_IP>}" >/dev/null 2>&1; then log "<ROBOT_IP> answers ping"; fi
log "done: $HOST_OUT"
