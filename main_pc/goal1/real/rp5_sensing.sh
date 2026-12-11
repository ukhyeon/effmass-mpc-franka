#!/usr/bin/env bash
# Design memo (public repo, 2026-12)
# Role: starts the perception (hrc_ws, not in this repo) with the camera pose of this setup, in a clean environment.
# In/out: out folder + camera pose file -> perception process (HUMAN_PERCEPTION_WRAPPER, HRC_WS).
# Why: the perception start needs env -i and a few variables; this is the only place that knows them.
# rp5_sensing.sh <out_dir> - real: hrc_ws sensing_node with the real camera and the rp5 camera pose.
#   Same as env_check/scripts/lv_run_sensing.sh (env -i, writes redirected to <out_dir>, domain ${LV_DOMAIN:-30}, localhost),
#   plus HRC_CAMERA_POSE_FILE=goal1/config/camera_pose_rp5.yaml (override with RP5_POSE=<file>). hrc_ws is not changed.
#   lv_run_sensing.sh starts from env -i, so the variable cannot be passed through it; hence this copy.
#   MPS (2026-11-20): env RP5_MPS_THREADS=P (1..100) passes CUDA_MPS_ACTIVE_THREAD_PERCENTAGE=P to the sensing process (share of the
#   GPU it may use while an MPS daemon runs, goal1/real/rp5_mps.sh on; start MPS before this script). Unset = not passed (as before).
#   Body filter (2026-11-23): LV_FILTER_BODY_ALPHA (default here 0.4; hrc_ws 0.5; empty = hrc_ws as is) = new-frame weight of the
#   sensing body joint and global rotation filters (lv_sensing_wrapper.py; record <out_dir>/filter_override.json).
set -euo pipefail
OUT="$(realpath -m "${1:?out_dir}")"; mkdir -p "$OUT"
POSE="$(realpath "${RP5_POSE:-${EFFMASS_ROOT:-$HOME/effmass_mpc}/goal1/config/camera_pose_rp5.yaml}")"
[[ -f $POSE ]] || { echo "pose file $POSE not found"; exit 2; }
MPSENV=()
if [[ -n ${RP5_MPS_THREADS:-} ]]; then
  [[ $RP5_MPS_THREADS =~ ^[0-9]+$ && $RP5_MPS_THREADS -ge 1 && $RP5_MPS_THREADS -le 100 ]] || { echo "RP5_MPS_THREADS must be 1..100"; exit 2; }
  pgrep -u "$(id -u)" -f '^(/usr/bin/)?nvidia-cuda-mps-control' > /dev/null || echo "[rp5] WARNING: RP5_MPS_THREADS set but no MPS daemon runs (rp5_mps.sh on); it has no effect"
  MPSENV=(CUDA_MPS_ACTIVE_THREAD_PERCENTAGE="$RP5_MPS_THREADS"); echo "[rp5] MPS: CUDA_MPS_ACTIVE_THREAD_PERCENTAGE=$RP5_MPS_THREADS for the sensing process"
fi
echo "[rp5] camera pose file: $POSE"; grep -E '^(yaw_deg|t):' "$POSE"
exec env -i HOME="$HOME" USER="${USER:-$(id -un)}" LOGNAME="${LOGNAME:-$(id -un)}" SHELL=/bin/bash TERM="${TERM:-xterm}" \
  LANG="${LANG:-C.UTF-8}" PATH=/usr/local/cuda/bin:/usr/local/sbin:/usr/local/bin:/usr/sbin:/usr/bin:/sbin:/bin PYTHONUNBUFFERED=1 \
  LD_LIBRARY_PATH=/usr/local/cuda/lib64:/usr/local/lib \
  DISPLAY="${DISPLAY:-:0}" XAUTHORITY="${XAUTHORITY:-/run/user/1000/gdm/Xauthority}" XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/1000}" \
  PYTHONDONTWRITEBYTECODE=1 HRC_WS="${HRC_WS:-$HOME/hrc_ws}" ROS_DOMAIN_ID="${LV_DOMAIN:-30}" ROS_LOCALHOST_ONLY=1 ROS_LOG_DIR="${EFFMASS_ROOT:-$HOME/effmass_mpc}/env_check/ros_log" \
  LV_SENSING_OUT="$OUT" LV_SENSING_NOVIS="${LV_SENSING_NOVIS:-1}" LV_SENSING_SAVEVIS="${LV_SENSING_SAVEVIS:-0}" LV_FILTER_BODY_ALPHA="${LV_FILTER_BODY_ALPHA-0.4}" \
  HRC_CAMERA_POSE_FILE="$POSE" HUMAN_PERCEPTION_WRAPPER="${HUMAN_PERCEPTION_WRAPPER:?perception wrapper (hrc_ws side, not in this repository); see hosts.env.example}" "${MPSENV[@]}" \
  bash -c 'cd "$LV_SENSING_OUT"; set +u; source /opt/ros/humble/setup.bash; source "$HRC_WS/install/setup.bash"; set -u; exec /usr/bin/python3 "$HUMAN_PERCEPTION_WRAPPER"'
