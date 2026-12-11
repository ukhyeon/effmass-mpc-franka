#!/bin/bash
# Design memo (public repo, 2026-12)
# Role: the control-PC run and stop sequence (steps 0-5): home, bridge controller, gateway, bag recording, ordered stop; step 5 = live link to the main PC.
# In/out: step + options (real_run.sh types them in the tmux session) -> result folder ~/franka_ws/franka_ros2/_real_results/<session>; exit 0, 8 (reflex), 9 (home failed).
# Why: the robot side must start and stop in a fixed order; the header below is the original working note (dates, decisions).
# 실물 3단계 실행 스크립트 (초안, 2026-11-19 작성·결정 반영, 아직 실행한 적 없음). 호스트에서 실행.
#
#   run_real_step3.sh                                   -> 할 일만 출력 (아무것도 실행하지 않음)
#   run_real_step3.sh --execute 0                       -> ⓪ 공식 move_to_start 예제로 홈에 두기
#   run_real_step3.sh --execute 1 --generator current   -> ① 제자리 유지 (current, ruckig 각각 한 번)
#   run_real_step3.sh --execute 2 --generator ruckig    -> ② 느린 왕복   (current, ruckig 각각 한 번)
#   run_real_step3.sh --execute 3                       -> ③ 저속 기록 재생. 생성기는 아래 STEP3_GENERATOR (미정이면 거부)
#   run_real_step3.sh --execute 4 --cut A|B             -> ④ 움직이는 중 끊김 (2026-11-19 추가). ③과 같은 설정·기록을 재생하다
#                                                          CSV 줄 CUT_A/CUT_B 뒤 보내기를 멈춘다. 다시 보내지 않음. 생성기 STEP4_GENERATOR
#   run_real_step3.sh --execute 5 [--duration S]        -> ⑤ 실시간 연결 "live" (2026-11-19 추가, 백업 backup_20261119_before_live/).
#                                                          ③과 같은 브리지 설정. target_source 대신 게이트웨이(c6, taskset -c 0-10,12-15)를 띄우고
#                                                          목표는 네트워크(도메인 42 /mpc/joint_trajectory)에서만 받는다. S 는 launch 전체 시간,
#                                                          목표를 기다리는 시간은 S - 25 s. 그 뒤 기존 정지 순서, 게이트웨이는 launch INT 뒤에 내린다.
#   (2026-11-20 추가, 백업 backup_20261120_before_remote/)
#   --end-after-idle S  ⑤ 전용. 첫 목표를 받은 뒤 S 초 동안 새 목표가 없으면 대기를 끝내고 정지 순서로 간다.
#                       첫 목표가 대기 안에 오지 않으면 지금처럼 --duration 으로 끝낸다. 목표 수는 게이트웨이의 진행 파일
#                       (gw_progress.txt, 1초마다 갱신)로 본다. ROS 도구는 쓰지 않는다. 판단 해상도 약 1 s.
#   --confirmed         "시작" 입력을 건너뛴다(원격 실행 전용). 자동 점검은 그대로 하고, 어긋나면 지금처럼 0 아닌 코드로 중단.
#   (2026-11-21 추가, 백업 controller_dev/home_bridge/backup_20261121_163621_before_home/)
#   --home-in-bridge    ⑤ 전용. 브리지가 켜지면 먼저 home(⓪ 예제와 같은 관절값)으로 Ruckig 로 천천히 간다(home_on_activate).
#                       그동안 목표는 브리지가 버린다. launch.log 의 "home arrived" 를 본 뒤 run.log 에 "home 도착" 을 남기고
#                       그다음에 "목표 기다림" 을 남긴다. home 이동 실패(시간 초과, 한계, 오류)면 목표를 기다리지 않고 정지 순서 뒤
#                       종료 코드 9 (충돌 감지 반사면 8). 이 옵션을 쓰면 ⓪ 를 따로 부르지 않아도 된다. 이미 home 이면 움직이지 않는다.
#   원격에서 읽는 run.log 줄: "목표 기다림 …"(⑤ 준비됨), "끝. 결과: <경로>"(끝).
# bag 폴더 이름은 bag_<시각> (2026-11-19, 이름 겹침 방지).
# (2026-12-02 night1202 copy = installed night1130 e2e echo version + night1202 plan modes, ~/franka_ws/docs/ENABLE_PLAN.md)
#   bridge plan / filter modes: step 5 only, default OFF.
#   ON only when the switch file ~/franka_ws/switches/BRIDGE_PLAN_ON exists: then step 5 sources the overlay workspace
#   /ros2_ws/src/_plan_ws/install (bridge + gateway copies) after /ros2_ws/install, starts the overlay gateway, and adds
#   the switch file's "key: value" lines to the bridge settings (allowed keys below; anything else refuses to start).
#   Switch file absent = the same commands, binaries and settings as before (GW_BIN / GW_EXTRA keep their old values).
# (2026-11-30 night1130 copy, ~/franka_ws/docs/ENABLE_E2E.md) --e2e-echo: step 5 only, default OFF.
#   ON = flag --e2e-echo, or the switch file ~/franka_ws/switches/E2E_ECHO_ON exists (step 5 only; other steps ignore it).
#   ON records /mpc/e2e_echo (domain 42, net tools profile, same as traj_sender) into <result>/e2e_echo_bag_<HHMMSS>
#   with a second 'ros2 bag record'. Name does not start with bag_ so tools that glob bag_* are not affected.
#   OFF: every command, file and run.log line is the same as the original script.
#
# 실행 모드에서도 시작 직전에 터미널에 "시작"을 입력해야 진행한다. 단계는 한 번에 하나만 한다.
#
# 2026-11-19 밤 바꿈 (바꾸기 전 사본 backup_20261119_before_shutdown_dom41/, 근거 SHUTDOWN_DOMAIN41.md):
#  - ROS_DOMAIN_ID=41 (+ ROS_LOCALHOST_ONLY=1 유지). EXEC 를 쓰는 bag, launch, spawner, 목표 발행기, ros2 control, daemon 모두.
#  - 끄는 순서: 명령 인터페이스를 쥔 컨트롤러(브리지, ⓪은 move_to_start)를 먼저 switch_controllers 로 끈다
#    -> franka_hardware perform_command_mode_switch -> stopRobot -> libfranka cancelMotion(StopMove)로 제어 모드가 정상 종료
#    -> list_controllers 로 inactive 확인, launch.log 에 새 오류가 없는지 확인 -> 그다음 launch INT.
#    ros2 control 명령은 이 정지 단계에서만 쓴다(예외). launch 의 timeout 은 정지 단계가 끝나기 전에 걸리지 않게 늘렸다(안전망).
#  - --fake: 같은 순서를 가짜 하드웨어로 (robot_ip 127.0.0.1, 로봇 ping 이 응답하면 거부, use_robot_time false,
#    ⓪은 example.launch.py 에 가짜 하드웨어 설정 복사본을 준다, 결과는 _real_results_fake/)
# 순서: ⓪ → ① current → ① ruckig → ② current → ② ruckig → ③ (README.md 1절). ④ 움직이는 중 끊김은 다음 실물 실행.
#
# 지키는 것 (README.md 2절):
#  - 실행 중에는 ros2 bag 기록만 한다. ros2 param get / topic hz / topic echo / control list / switch_controllers 없음.
#  - 브리지는 단계 시작 전에 spawner로 한 번만 켠다. 단계가 끝나면 목표를 멈춰 브리지의 끊김 처리(0.1 s)로 서게 하고,
#    그 뒤 launch를 INT로 끝낸다(이때 controller_manager가 컨트롤러를 끈다).
#  - 브리지 코드와 설정 파일은 고치지 않는다. 설정은 실행 폴더에 복사본을 만들어 몇 줄만 덮어쓴다.
set -u

# ---- 결정된 값 (2026-11-19 사용자 결정) ----
VSCALE=0.12          # position_velocity_scale (기본 0.9)
AMAX=4.0             # position_max_acceleration rad/s^2 (기본 8)
JMAX=4000.0          # position_max_jerk rad/s^3 (기본 그대로)
DEBUG_EVERY_N=10     # debug 토픽은 10주기마다 (지표는 robot_state로 계산)
CSVNAME=slowc_acc10_m1b_AB_uni_s0.csv   # ③ 재생 기록 (이것만)
STEP3_GENERATOR="ruckig"   # ③ 생성기 (2026-11-19 결정: Ruckig 4구간. current는 대안으로 남김). 비어 있으면 ③ 실행 거부.
# ④ (2026-11-19): ③과 같은 기록에서 끊는 줄. 오프라인 선택 근거 step4_offline.py / STEP4_PREP.md
#   A = 31 (기록 0.52 s, 목표 관절 속도 최대: J4 0.189 rad/s), B = 69 (1.15 s, 둘째 속도 봉우리: J4 0.124 rad/s)
#   순서 (2026-11-19 사용자 결정): B 먼저(느린 곳), 그다음 A. 각 ④ 앞에 ⓪ 홈. analyze_step4.py 불합격이면 다음 끊김으로 가지 않는다.
STEP4_GENERATOR="ruckig"
CUT_A=31
CUT_B=69
# ⑤ live (2026-11-19): 게이트웨이 설정 (controller_dev/c6, T2 통과 설정)
LIVE_GENERATOR="ruckig"
MAIN_IP=${MAIN_IP:-<MAIN_PC>}          # 메인 PC (공유기, --main-ip 로 바꿈)
WIRED_IF=${WIRED_IF:-<CTRL_WIRED_IF>}        # 제어 PC 유선 카드 (메인 PC 쪽)
GW_CPUS=0-10,12-15              # 게이트웨이 CPU: 11(로봇 패킷 처리) 제외, 보통 우선순위
LIVE_STARTUP=25                 # ⑤: --duration 중 켜기·정지 여유. 목표를 기다리는 시간 = DUR - LIVE_STARTUP
HOME_TIMEOUT=30.0               # --home-in-bridge: 브리지 home_timeout (이 안에 도착 못 하면 브리지가 감속 정지, 코드 9)
HOME_WAIT=40                    # --home-in-bridge: 스크립트가 "home arrived" 줄을 기다리는 최대 s. launch·bag 안전망 시간에 더한다

GEN=""; STEP=""; DUR=""; SESSION=""; CUT=""; FAKE=0; IDLE_END=""; CONFIRMED=0; OPT_V=""; OPT_A=""; OPT_J=""; SMOOTH=0; HOME_BR=0
E2E=0; E2E_SRC=""   # (night1130) --e2e-echo
E2E_SWITCH=$HOME/franka_ws/switches/E2E_ECHO_ON   # (night1130) switch file, step 5 only
E2E_TOPIC=/mpc/e2e_echo
while [ $# -gt 0 ]; do
  case $1 in
    --generator) GEN=$2; shift 2;;
    --cut) CUT=$2; shift 2;;            # ④: A 또는 B
    --execute) STEP=$2; shift 2;;
    --duration) DUR=$2; shift 2;;
    --session) SESSION=$2; shift 2;;   # 결과 상위 폴더 이름 (기본 <날짜>_step3). 2026-11-19 추가
    --fake) FAKE=1; shift;;             # 가짜 하드웨어 판 (2026-11-19 밤 추가)
    --main-ip) MAIN_IP=$2; shift 2;;    # ⑤ 메인 PC 주소 (2026-11-19 추가)
    --end-after-idle) IDLE_END=$2; shift 2;;   # ⑤ 전용 (2026-11-20 추가)
    --confirmed) CONFIRMED=1; shift;;          # "시작" 입력 건너뜀, 원격 전용 (2026-11-20 추가)
    --vel-scale) OPT_V=$2; shift 2;;           # ③·⑤ position_velocity_scale (2026-11-20 추가, 없으면 VSCALE)
    --acc) OPT_A=$2; shift 2;;                 # ③·⑤ position_max_acceleration = ruckig_max_acceleration (없으면 AMAX)
    --jerk) OPT_J=$2; shift 2;;                # ③·⑤ position_max_jerk = ruckig_max_jerk (없으면 JMAX)
    --bridge-smooth) SMOOTH=1; shift;;         # ③·⑤ 브리지 출력 매끄럽게 (2026-11-20 추가): ruckig_velocity_fit 4 + ruckig_post_filter 14
    --home-in-bridge) HOME_BR=1; shift;;       # ⑤ 브리지가 켠 뒤 먼저 home 으로 감 (2026-11-21 추가)
    --e2e-echo) E2E=1; E2E_SRC="flag"; shift;;  # (night1130) step 5: also record /mpc/e2e_echo (domain 42)
    *) echo "모르는 인자: $1"; exit 1;;
  esac
done

C=franka_ros2
NS=/NS_1
ROBOT_IP=${ROBOT_IP:?set ROBOT_IP=<ROBOT_IP>, the robot address}; ROBOT_NET_IP=$ROBOT_IP   # (public copy) addresses are variables
WS=$HOME/franka_ws
HERE=$WS/run
BRIDGE_CFG=$WS/franka_ros2/fr3_mpc_bridge/config/mpc_fake_controllers.yaml   # 읽기만 함 (복사해서 씀)
CSV_DIR=$WS/controller_dev/jtc/mpc_traj_export/real_prep1/export_mpc_cmd/slowc_acc10
DAY=$(date +%Y%m%d)
SRC='source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash;'
GW_BIN=/ros2_ws/install/c6_gateway/lib/c6_gateway/c6_gateway_node   # (night1202) the switch file points it to the overlay
GW_EXTRA=""                                                         # (night1202) extra gateway parameters (switch file only)
NB=0; NB_LINES=""; NB_SWITCH=$HOME/franka_ws/switches/BRIDGE_PLAN_ON   # (night1202) switch file, step 5 only
NB_WS=/ros2_ws/src/_plan_ws/install
EXEC="docker exec -e ROS_LOCALHOST_ONLY=1 -e ROS_DOMAIN_ID=41 $C bash -c"   # 도메인 41 (c6/T2_PREP.md 5.1 방식 A)
ERR_RE='reflex|aborted|ControlException|_violation|discontinuity'   # analyze_step3.py 와 같은 오류 낱말
STOP_WAIT=1     # 컨트롤러를 끈 뒤 확인까지 기다리는 시간 s
USE_FAKE=false
if [ "$FAKE" = 1 ]; then ROBOT_IP=127.0.0.1; USE_FAKE=true; fi
CTRL=mpc_target_controller
# 2026-11-19 밤: 실행 중 부하를 줄이려고 분석에 쓰는 토픽만 기록한다 (franka/joint_states 1 kHz, joint_states, /rosout 뺌.
# 경고·오류 문장은 launch.log에 남는다)
BAG_TOPICS="$NS/$CTRL/debug $NS/$CTRL/target $NS/franka_robot_state_broadcaster/robot_state"
BAGNAME=bag_$(date +%H%M%S)   # bag 폴더 이름에 시각 (2026-11-19, 이름 겹침 방지)

# launch 최대 시간. 목표 발행기의 최악 시간 상한(budget)은 이 값 - 20 s (켜기까지 약 15 s + 정지 여유).
# ② 최악 38 s, ③ 최악 약 47 s (홈에서 출발할 때. 다가가기 12.9 s 포함).
# ④: 다가가기 최대 약 13 s + 도착 확인 최대 15 s + 재생 1.2 s 까지 = 최악 약 29 s (budget = 60 - 20 = 40 s)
default_dur() { case $1 in 0) echo 15;; 1) echo 30;; 2) echo 70;; 3) echo 100;; 4) echo 60;; 5) echo 120;; esac; }
step_name() { case $1 in 0) echo home;; 1) echo hold;; 2) echo roundtrip;; 3) echo replay;; 4) echo cut${CUT};; 5) echo live;; esac; }
cut_row() { case $1 in A) echo $CUT_A;; B) echo $CUT_B;; esac; }
gen_text() { if [ "$1" = 5 ]; then echo "$LIVE_GENERATOR"; elif [ "$1" = 4 ]; then echo "$STEP4_GENERATOR (끊는 곳 ${CUT:-A 또는 B})"; elif [ "$1" = 3 ]; then echo "${STEP3_GENERATOR:-미정(가짜 HW 비교 뒤 정함)}"; elif [ "$1" = 0 ]; then echo "공식 예제"; else echo "${GEN:-current 와 ruckig 각각 한 번}"; fi; }

# 브리지 설정에 덮어쓸 줄 (실행 폴더의 복사본에만 적용). $1 = 생성기
overrides() {
  echo "command_mode: position"
  if [ "$FAKE" = 1 ]; then echo "use_robot_time: false"; else echo "use_robot_time: true"; fi   # 가짜 하드웨어에는 robot_time 이 없다
  echo "target_timeout: 0.1"
  echo "debug_publish_every_n: $DEBUG_EVERY_N"
  echo "trajectory_generator: $1"           # current | ruckig (fr3_mpc_bridge mpc_target_controller.cpp on_init, 확인함)
  echo "position_velocity_scale: $VSCALE"
  echo "position_max_acceleration: $AMAX"
  echo "position_max_jerk: $JMAX"
  # Ruckig 한계도 같은 값. 속도는 position_velocity_scale 을 두 생성기가 같이 쓴다. lookahead 4 는 기본값이지만 적어 둔다.
  if [ "$1" = ruckig ]; then echo "ruckig_max_acceleration: $AMAX"; echo "ruckig_max_jerk: $JMAX"; echo "ruckig_lookahead: 4"; fi
  # --bridge-smooth (2026-11-20): 목표 속도 = 최근 4 목표 직선 맞춤, 1 ms 명령 = 삼각 이동 평균 14 주기 (지연 +13 ms, 한계 보존)
  if [ "$1" = ruckig ] && [ "$SMOOTH" = 1 ]; then echo "ruckig_velocity_fit: 4"; echo "ruckig_post_filter: 14"; fi
  # (night1202) switch file lines last, so they replace the lines above (same key -> replaced in controllers.yaml)
  if [ "$NB" = 1 ] && [ "$1" = ruckig ]; then printf '%s\n' "$NB_LINES"; fi
  echo "bad_state_stop_cycles: 10"          # 상태 NaN이 10주기 이어지면 감속 정지 (기본값, 적어 둠)
  echo "initial_command_from_q_d: true"     # 켠 뒤 첫 명령을 로봇 q_d에서 시작 (기본값, 적어 둠. use_robot_time: true 일 때만 쓰임)
  # --home-in-bridge (2026-11-21): 켠 뒤 home 으로 먼저 이동. home 값·속도 0.4/0.5·가속 1.0·저크 5.0 은 브리지 기본값(⓪ 예제 이하)
  if [ "$HOME_BR" = 1 ]; then echo "home_on_activate: true"; echo "home_timeout: $HOME_TIMEOUT"; fi
}

print_plan() {
  local s=$1 d; d=${DUR:-$(default_dur $s)}
  echo "=== 단계 $s ($(step_name $s)), 생성기 $(gen_text $s), 최대 ${d} s ==="
  echo "  [시작 전] 현장 점검표(README.md 4절) 확인 -> 터미널에 '시작' 입력"
  echo "  [자동 점검] realtime 커널 / 컨테이너 $C 실행 중 / 컨테이너 안 ros2 프로세스 없음 / ping $ROBOT_IP 응답 / eno1 인터럽트 CPU의 ksoftirqd SCHED_FIFO / 결과 폴더 없음"
  if [ "$s" = 0 ]; then
    echo "  [1] ros2 bag record $NS/franka_robot_state_broadcaster/robot_state"
    echo "  [2] ros2 launch franka_bringup example.launch.py controller_names:=move_to_start_example_controller (${d} s 뒤 정지 순서, timeout $((d + 20)) s 안전망)"
    echo "  [정지] 1/3 switch_controllers --deactivate move_to_start_example_controller -> 2/3 inactive·새 오류 0 확인 -> 3/3 launch INT"
    echo "      (11-19 2b와 같은 방식. 도착 판단은 끝난 뒤 bag으로 한다. param get 없음)"
    echo "  [3] bag 종료, 남은 프로세스 확인"
    echo; return
  fi
  echo "  [설정] $BRIDGE_CFG 를 결과 폴더에 복사하고 덮어쓸 줄:"
  overrides "$( if [ "$s" = 5 ]; then echo "$LIVE_GENERATOR"; elif [ "$s" = 4 ]; then echo "$STEP4_GENERATOR"; elif [ "$s" = 3 ]; then echo "${STEP3_GENERATOR:-<미정>}"; else echo "${GEN:-<current|ruckig>}"; fi)" | sed 's/^/           /'
  echo "  [1] ros2 bag record: $BAG_TOPICS"
  echo "  [2] ros2 launch franka_bringup franka.launch.py robot_ip:=$ROBOT_IP namespace:=${NS#/} use_fake_hardware:=$USE_FAKE (도메인 41)"
  echo "        load_gripper:=false controllers_yaml:=<결과 폴더>/controllers.yaml  (timeout --signal=INT ${d} s)"
  echo "  [3] 12 s 뒤 spawner $CTRL -c $NS/controller_manager  (한 번만. 실패하면 목표를 보내지 않고 launch 종료)"
  case $s in
    1) echo "  [4] 목표를 보내지 않는다. 브리지는 켤 때 자세를 유지한다(holding).";;
    2) echo "  [4] target_source.py roundtrip: 도착 확인(0.01 rad, 0.5 s, 최대 15 s) 뒤 공식 예제 크기 왕복"
       echo "        (7관절 모두, 진폭 0.0785 rad = 4.5 도, 주기 10 s, 2번, 최대 0.025 rad/s)";;
    4) echo "  [4] target_source.py replay --csv $CSVNAME --cut-at <A: $CUT_A | B: $CUT_B>"
       echo "        지금 자세 -> 기록 첫 자세를 0.15 rad/s 이하로 잇고, 도착 확인 뒤 재생하다가 그 줄 뒤 보내기를 멈춘다"
       echo "        (끝 자세 유지·돌아오기 없음, 다시 보내지 않음). 브리지 끊김 처리로 선 뒤 5 s 더 기록";;
    5) echo "  [4] 게이트웨이(taskset -c $GW_CPUS, 제어 41 + 네트워크 42, 유선 $WIRED_IF, 초기 상대 $MAIN_IP)를 띄운다"
       echo "        목표는 메인 PC 가 /mpc/joint_trajectory(도메인 42)로 보낸다. 로컬에서는 보내지 않는다. $((d - LIVE_STARTUP)) s 기다림."
       [ "$HOME_BR" = 1 ] && echo "        --home-in-bridge: 브리지가 켜지면 먼저 home 으로 간다(목표 무시). launch.log 'home arrived' 뒤 'home 도착', 그다음 '목표 기다림'. 최대 $HOME_WAIT s, 실패면 코드 9"
       [ -n "$IDLE_END" ] && echo "        --end-after-idle $IDLE_END: 첫 목표 뒤 $IDLE_END s 동안 새 목표가 없으면 대기를 끝낸다 (게이트웨이 진행 파일, 약 1 s 해상도)"
       echo "        목표가 오지 않으면 브리지는 지금 자세를 유지한다. 정지 3/3(launch INT) 뒤에 게이트웨이를 INT 로 내린다"
       [ "$E2E" = 1 ] && echo "        e2e echo ON ($E2E_SRC): second ros2 bag record of $E2E_TOPIC (domain 42, profiles/fastdds_c6_net_tools.xml) -> e2e_echo_bag_<HHMMSS>"
       :;;
    3) echo "  [4] target_source.py replay --csv $CSVNAME"
       echo "        지금 자세(홈) -> 기록 첫 자세를 관절마다 0.15 rad/s 이하로 잇고, 도착 확인 뒤 재생, 끝나면 0.15 rad/s 이하로 돌아옴";;
  esac
  echo "  [5] 목표를 멈춘다 -> 브리지가 0.1 s 뒤 멈춤 상태로 감속 정지 -> 3 s 뒤 정지 순서:"
  echo "      1/3 switch_controllers --deactivate $CTRL (제어 모드 정상 종료) -> 2/3 inactive·새 오류 0 확인 -> 3/3 launch INT"
  echo "  [6] bag 종료, 컨테이너 안 남은 ros2 프로세스 확인. 호스트 ps 기록은 시작(컨트롤러 켠 뒤)과 끝(목표를 멈춘 뒤)에 한 번씩."
  echo
}

if [ -z "$STEP" ]; then
  echo "아무것도 실행하지 않습니다. 실행하려면 --execute <0-5> 를 주세요 (1, 2는 --generator, 4는 --cut 도)."
  echo "한계: velocity_scale $VSCALE, max_acceleration $AMAX, max_jerk $JMAX, debug 매 $DEBUG_EVERY_N 주기"
  echo
  for s in 0 1 2 3 4 5; do print_plan $s; done
  exit 0
fi

# ---------------------------------------------------------------- 실행 모드
# (2026-11-20, remote start via tmux; copy before this change: backup_20261120_before_exitfile/)
# On every exit of an execute run the exit code goes to the session folder: <_real_results(_fake)>/<session>/exit_<step>.txt
# one line "EXIT=<code> <HH:MM:SS> <result folder>". If that file already exists (same session and step), exit_<step>_<HHMMSS>.txt.
SESS_DIR=$WS/franka_ros2/$( [ "$FAKE" = 1 ] && echo _real_results_fake || echo _real_results )/${SESSION:-${DAY}_step3}
write_exit() {
  local rc=$? f
  mkdir -p "$SESS_DIR"; f="$SESS_DIR/exit_${STEP}.txt"
  [ -e "$f" ] && f="$SESS_DIR/exit_${STEP}_$(date +%H%M%S).txt"
  # (2026-11-20 밤) 코드 8 이면 끝에 " reflex(<이름>)" 를 붙인다 (예: EXIT=8 18:25:09 <폴더> reflex(cartesian_reflex))
  echo "EXIT=$rc $(date +%H:%M:%S) $( [ -n "${HOST_OUT:-}" ] && [ -d "$HOST_OUT" ] && echo "$HOST_OUT" || echo - )$( [ "$rc" = 8 ] && echo " reflex(${REFLEX_COLL:-?})" )" > "$f"
}
trap write_exit EXIT
# interrupted runs must not look like EXIT=0 (copy before this line: backup_20261120_before_exitsig/): Ctrl+C 130, TERM 143, HUP 129
# (초안 2026-11-20, SCRIPT_REVIEW.md F1) launch 뒤에 신호가 오면 바로 끝내지 않고 정지 순서를 돈 뒤 그 코드로 끝낸다.
# 컨테이너 안 프로세스(목표 발행기, launch, 게이트웨이, bag)는 docker exec 클라이언트가 죽어도 남으므로 직접 끈다.
on_signal() {
  local rc=$1
  trap '' INT TERM HUP
  if [ -z "${LAUNCH_PID:-}" ]; then
    [ -n "${BAG_PID:-}" ] && docker exec $C bash -c 'pkill -INT -f "^[^ ]*python3 [^ ]*/ros2 bag record"' 2>/dev/null
    exit "$rc"
  fi
  log "신호를 받음 (코드 $rc) -> 목표 발행기를 멈추고 정지 순서를 돈 뒤 끝낸다"
  docker exec $C bash -c "pkill -INT -f 'target_source.py'" 2>/dev/null
  [ "${SPAWNED:-0}" = 1 ] && stop_first "$STOP_CTRL"
  log "정지 3/3: launch 끝내기 (INT, 신호 경로)"
  docker exec $C bash -c "pkill -INT -f '^[^ ]*python3 [^ ]*/ros2 launch franka_bringup'" 2>/dev/null
  wait $LAUNCH_PID 2>/dev/null
  if [ "$STEP" = 5 ]; then
    docker exec $C bash -c "pkill -INT -f c6_gateway_node" 2>/dev/null
    for i in $(seq 1 20); do docker exec $C pgrep -f c6_gateway_node >/dev/null 2>&1 || break; sleep 0.25; done
  fi
  stop_bag
  exit "$rc"
}
trap 'on_signal 130' INT; trap 'on_signal 143' TERM; trap 'on_signal 129' HUP
# 긴 기다림은 sleep & wait 로 한다. bash 는 앞쪽(foreground) 명령이 끝날 때까지 trap 을 미루지만 wait 는 신호로 바로 깬다.
nap() { sleep "$1" & wait $!; }
case $STEP in 0|1|2|3|4|5) ;; *) echo "--execute 는 0, 1, 2, 3, 4, 5 중 하나"; exit 1;; esac
if [ "$STEP" = 1 ] || [ "$STEP" = 2 ]; then
  case $GEN in current|ruckig) ;; *) echo "단계 $STEP 은 --generator current 또는 ruckig 를 줘야 합니다"; exit 1;; esac
elif [ "$STEP" = 5 ]; then
  if [ -n "$IDLE_END" ]; then
    echo "$IDLE_END" | grep -qE '^[0-9]+$' && [ "$IDLE_END" -ge 1 ] || { echo "--end-after-idle 는 1 이상 정수 초"; exit 1; }
  fi
  [ -n "$GEN" ] && echo "⑤ 에서는 --generator 를 쓰지 않습니다 (LIVE_GENERATOR 를 씀)."
  GEN=$LIVE_GENERATOR
elif [ "$STEP" = 4 ]; then
  [ -n "$GEN" ] && echo "④ 에서는 --generator 를 쓰지 않습니다 (STEP4_GENERATOR 를 씀)."
  case $CUT in A|B) ;; *) echo "④ 는 --cut A 또는 --cut B 를 줘야 합니다"; exit 1;; esac
  GEN=$STEP4_GENERATOR
elif [ "$STEP" = 3 ]; then
  [ -n "$GEN" ] && echo "③ 에서는 --generator 를 쓰지 않습니다 (STEP3_GENERATOR 를 씀)."
  case $STEP3_GENERATOR in current|ruckig) GEN=$STEP3_GENERATOR;;
    *) echo "③ 생성기가 아직 정해지지 않았습니다. 가짜 하드웨어 비교 뒤 스크립트의 STEP3_GENERATOR 에 적어 주세요."; exit 1;; esac
else
  GEN=example
fi
[ -n "$IDLE_END" ] && [ "$STEP" != 5 ] && { echo "--end-after-idle 은 ⑤(--execute 5) 전용"; exit 1; }
# 속도 옵션 (2026-11-20 추가, 백업 backup_20261120_before_speedopts/): ③·⑤ 전용. 범위: 0 < V <= 1, 0 < A <= 10 (FR3 사양), 0 < J <= 5000 (FR3 사양)
if [ -n "$OPT_V$OPT_A$OPT_J" ]; then
  case $STEP in 3|5) ;; *) echo "--vel-scale/--acc/--jerk 는 ③·⑤ 전용"; exit 1;; esac
  inrange() { awk -v x="$1" -v hi="$2" 'BEGIN{ exit !(x ~ /^[0-9]*\.?[0-9]+$/ && x > 0 && x <= hi) }'; }
  [ -z "$OPT_V" ] || inrange "$OPT_V" 1    || { echo "--vel-scale 는 0 < V <= 1"; exit 1; }
  [ -z "$OPT_A" ] || inrange "$OPT_A" 10   || { echo "--acc 는 0 < A <= 10"; exit 1; }
  [ -z "$OPT_J" ] || inrange "$OPT_J" 5000 || { echo "--jerk 는 0 < J <= 5000"; exit 1; }
  # 항상 실수로 쓴다 (2026-11-20 고침, 백업 backup_20261120_before_floatfix/): 제어기는 double 로 선언해서
  # 정수(예: 1500)는 "invalid type: expected [double] got [integer]" 로 초기화에 실패한다.
  tofloat() { awk -v x="$1" 'BEGIN{ s = sprintf("%.6g", x); if (s !~ /[.e]/) s = s ".0"; print s }'; }
  [ -z "$OPT_V" ] || OPT_V=$(tofloat "$OPT_V")
  [ -z "$OPT_A" ] || OPT_A=$(tofloat "$OPT_A")
  [ -z "$OPT_J" ] || OPT_J=$(tofloat "$OPT_J")
  VSCALE=${OPT_V:-$VSCALE}; AMAX=${OPT_A:-$AMAX}; JMAX=${OPT_J:-$JMAX}
fi
[ "$SMOOTH" = 1 ] && { case $STEP in 3|5) ;; *) echo "--bridge-smooth 는 ③·⑤ 전용"; exit 1;; esac; }
[ "$HOME_BR" = 1 ] && [ "$STEP" != 5 ] && { echo "--home-in-bridge 는 ⑤(--execute 5) 전용"; exit 1; }
HOME_EXTRA=0; [ "$HOME_BR" = 1 ] && HOME_EXTRA=$HOME_WAIT   # launch·bag 안전망 timeout 에 더함 (옵션 끔이면 0, 지금과 같음)
# (night1130) e2e echo: flag only for step 5; the switch file turns it on for step 5 only.
[ "$E2E" = 1 ] && [ "$STEP" != 5 ] && { echo "--e2e-echo is for step 5 (--execute 5) only"; exit 1; }
[ "$STEP" = 5 ] && [ -e "$E2E_SWITCH" ] && [ "$E2E" = 0 ] && { E2E=1; E2E_SRC="switch file $E2E_SWITCH"; }
# (night1202) bridge plan / filter switch: step 5 only. Lines "key: value"; '#' comments and blank lines ignored.
if [ "$STEP" = 5 ] && [ -e "$NB_SWITCH" ]; then
  NB_LINES=$(grep -vE '^[[:space:]]*(#|$)' "$NB_SWITCH" | sed 's/[[:space:]]*$//')
  while IFS= read -r l; do
    echo "$l" | grep -qE '^(plan_mode: (off|A1|A2)|plan_lead: 0?\.[0-9]+|plan_stale: 0?\.[0-9]+|plan_sync_none: (true|false)|plan_p0v: (true|false)|ruckig_ma60: (true|false)|ruckig_post_filter: [0-9]+|ruckig_velocity_fit: [2-8])$' \
      || { echo "night1202 switch file $NB_SWITCH: line not allowed: '$l' -> not started"; exit 1; }
  done <<< "$NB_LINES"
  docker exec $C test -f $NB_WS/local_setup.bash -a -f $NB_WS/c6_gateway/lib/c6_gateway/c6_gateway_node \
    || { echo "night1202 switch file present but the overlay $NB_WS is not built -> not started"; exit 1; }
  NB=1
  SRC="$SRC source $NB_WS/local_setup.bash;"
  GW_BIN=$NB_WS/c6_gateway/lib/c6_gateway/c6_gateway_node
  echo "$NB_LINES" | grep -qE '^plan_mode: A[12]$' && GW_EXTRA=" -p forward_plan:=true"
fi
DUR=${DUR:-$(default_dur $STEP)}
# (초안, F4) --duration 은 정수 초. ⑤는 켜기·정지 여유(LIVE_STARTUP) + 5 s 이상, ①-④는 25 s 이상(목표 발행기 budget = DUR - 20).
echo "$DUR" | grep -qE '^[0-9]+$' || { echo "--duration 은 정수 초"; exit 1; }
case $STEP in
  5) [ "$DUR" -ge $((LIVE_STARTUP + 5)) ] || { echo "⑤ --duration 은 $((LIVE_STARTUP + 5)) s 이상"; exit 1; };;
  1|2|3|4) [ "$DUR" -ge 25 ] || { echo "단계 $STEP --duration 은 25 s 이상"; exit 1; };;
  0) [ "$DUR" -ge 5 ] || { echo "⓪ --duration 은 5 s 이상"; exit 1; };;
esac
NAME=$(step_name $STEP)
RUN=${SESSION:-${DAY}_step3}/${STEP}_${NAME}_${GEN}
RES=_real_results; [ "$FAKE" = 1 ] && RES=_real_results_fake
HOST_OUT=$WS/franka_ros2/$RES/$RUN
OUT=/ros2_ws/src/$RES/$RUN
ts() { date +%H:%M:%S.%N | cut -c1-12; }
log() { echo "[$(ts)] $*" | tee -a "$HOST_OUT/run.log"; }
leftover() {
  docker exec $C bash -c 'ps -eo pid,args | grep -v "bash -c" | grep -E "[r]os2|[s]pawner|[r]os2_control_node|[r]obot_state_publisher|[j]oint_state_publisher|[c]6_gateway" ' || true
}

print_plan $STEP
if [ -e "$HOST_OUT" ]; then echo "이미 있음: $HOST_OUT (덮어쓰지 않음)"; exit 2; fi
uname -r | grep -q realtime || { echo "realtime 커널이 아님 -> 중단"; exit 3; }
docker ps --format '{{.Names}}' | grep -qx $C || { echo "컨테이너 $C 가 꺼져 있음 -> 사용자에게 알리고 중단"; exit 3; }
L=$(leftover); if [ -n "$L" ]; then echo "컨테이너 안에 ros2 프로세스가 남아 있음 -> 중단"; echo "$L"; exit 3; fi
IRQ_BEFORE=$(grep eno1 /proc/interrupts | head -1)   # 아래 eno1 점검에서 ping 전후 비교에 씀
if [ "$FAKE" = 1 ]; then
  ping -c 3 -W 1 $ROBOT_NET_IP >/dev/null 2>&1 && { echo "가짜 하드웨어 판인데 로봇 $ROBOT_NET_IP 가 응답함 -> 중단"; exit 3; }
  echo "[가짜 하드웨어] 로봇 ping 무응답 확인, robot_ip $ROBOT_IP, use_fake_hardware true"
else
  ping -c 3 -W 1 $ROBOT_IP >/dev/null 2>&1 || { echo "로봇 $ROBOT_IP 응답 없음 -> 중단"; exit 3; }
fi

# eno1 수신 처리 점검 (2026-11-19 추가, controller_dev/skip_diag/REPORT.md).
# eno1(r8169)은 인터럽트 스레드가 없어 수신 처리가 인터럽트를 받은 CPU의 ksoftirqd로 간다. 그 ksoftirqd가 SCHED_FIFO가
# 아니면 로봇 패킷이 ms 단위로 기다려 명령을 놓친다. 그래서 그 CPU의 ksoftirqd가 SCHED_FIFO인지 확인한다.
# CPU 찾기: 위 ping 3번 전후의 /proc/interrupts eno1 줄에서 숫자가 늘어난 CPU. 늘어난 CPU가 없으면 합계가 가장 큰 CPU.
netrt_check() {
  local after cpus inc cpu pid pol
  after=$(grep -E 'eno1' /proc/interrupts | head -1)
  [ -n "$after" ] || { echo "[점검] /proc/interrupts 에 eno1 줄이 없음 -> 중단"; return 1; }
  cpus=$(nproc --all)
  inc=$(awk -v n="$cpus" 'NR==1{for(i=1;i<=n;i++)b[i]=$(i+1)} NR==2{for(i=1;i<=n;i++) if($(i+1)>b[i]) printf "%d ", i-1}' \
        <(echo "$IRQ_BEFORE") <(echo "$after"))
  if [ -n "$inc" ]; then cpu=$(echo $inc | awk '{print $1}'); src="ping 전후 증가: CPU $inc"
  else cpu=$(echo "$after" | awk -v n="$cpus" '{m=-1;c=0; for(i=1;i<=n;i++) if($(i+1)>m){m=$(i+1);c=i-1}; print c}'); src="증가 없음, 합계 최대"; fi
  [ "$(echo $inc | wc -w)" -le 1 ] || echo "[점검] 주의: eno1 인터럽트가 CPU 여러 개에서 늘어남 ($inc)"
  pid=$(pgrep -x "ksoftirqd/$cpu")
  pol=$(chrt -p "$pid" 2>/dev/null | tr '\n' ' ')
  echo "[점검] eno1 인터럽트 CPU $cpu ($src), ksoftirqd/$cpu pid $pid: $pol"
  if ! echo "$pol" | grep -q SCHED_FIFO; then
    echo "[점검] ksoftirqd/$cpu 가 SCHED_FIFO 가 아님 -> 실행하지 않음. 사용자가 실행할 명령:"
    echo "        sudo systemctl restart franka-net-rt.service"
    return 1
  fi
}
netrt_check || exit 3
# ⑤ 유선 카드 점검 (2026-11-20 추가, 백업 backup_20261120_before_wiredcheck/): 메인 PC 쪽 유선 카드에 IPv4 주소가 있고
# 메인 PC(--main-ip)로 가는 경로가 그 카드여야 한다. 아니면 launch 전에 멈춘다 (코드 3).
if [ "$STEP" = 5 ]; then
  W_IP=$(ip -4 -o addr show dev $WIRED_IF 2>/dev/null | awk '{print $4}' | cut -d/ -f1 | head -1)
  [ -n "$W_IP" ] || { echo "[점검] 유선 카드 $WIRED_IF 가 없거나 IPv4 주소가 없음 -> 중단"; exit 3; }
  W_RT=$(ip route get "$MAIN_IP" 2>/dev/null | head -1)
  echo "$W_RT" | grep -q "dev $WIRED_IF " || { echo "[점검] 메인 PC $MAIN_IP 로 가는 경로가 $WIRED_IF 가 아님 ($W_RT) -> 중단"; exit 3; }
  echo "[점검] 유선 카드 $WIRED_IF=$W_IP, 메인 PC $MAIN_IP 경로: $W_RT"
fi

if [ "$CONFIRMED" = 1 ]; then
  echo "--confirmed: '시작' 입력 건너뜀 (원격 실행, 현장 점검표는 원격 사용자가 확인)"
else
  read -r -p "현장 점검표를 확인했으면 '시작'을 입력하세요: " ANS
  [ "$ANS" = "시작" ] || { echo "입력이 '시작'이 아님 -> 중단"; exit 4; }
fi
mkdir -p "$HOST_OUT"
[ "$CONFIRMED" = 1 ] && echo "[$(ts)] --confirmed: '시작' 입력 건너뜀 (원격 실행)" >> "$HOST_OUT/run.log"

stop_bag() {
  docker exec $C bash -c 'pkill -INT -f "^[^ ]*python3 [^ ]*/ros2 bag record"'; wait $BAG_PID 2>/dev/null
  # (night1130) the INT above also stops the e2e echo recorder (same command name)
  if [ -n "${E2E_PID:-}" ]; then
    wait $E2E_PID 2>/dev/null
    log "e2e echo bag closed: $E2E_BAG, $(grep -m1 'message_count' "$HOST_OUT/$E2E_BAG/metadata.yaml" 2>/dev/null | tr -d ' ' || echo 'no metadata')"
  fi
  $EXEC "$SRC ros2 daemon stop" >/dev/null 2>&1
  L=$(leftover); if [ -n "$L" ]; then log "남은 프로세스 있음:"; echo "$L" | tee -a "$HOST_OUT/run.log"; else log "남은 프로세스 없음"; fi
  grep -n -i -E "reflex|libfranka|ControlException|error" "$HOST_OUT/launch.log" | head -20 | tee -a "$HOST_OUT/run.log"
  reflex_check "$HOST_OUT/launch.log"
  robot_mode_check
  log "끝. 결과: $HOST_OUT"
}

# (2026-11-20 밤) 로봇 반사 정지 판정 (launch.log 만 본다). libfranka 는 동작 중단을 모두
#   'Move command aborted: motion aborted by reflex! ["<이름>", ...]' 로 남긴다.
# 이름이 충돌 감지(cartesian_reflex, joint_reflex)면 정지 순서를 다 돈 뒤 종료 코드 8 (5, 6 다음, 7 보다 먼저).
# 다른 이름(communication_constraints_violation, joint_motion_generator_acceleration_discontinuity 등)은 "reflex:" 줄만 남기고
# 종료 코드는 그대로 둔다(정지 확인이 안 되면 7). robot_state 는 판정에 쓰지 않는다: 반사 정지 뒤 하드웨어 인터페이스가 상태를
# 새로 읽지 않아 broadcaster 가 멈춘 상태(robot time 고정, mode 2, 오류 필드 0)를 계속 낸다 (20261120_182324 에서 확인).
REFLEX_COLL=""; REFLEX_OTHER=""
reflex_check() {
  local lf=$1 names e t
  names=$(grep -o 'aborted by reflex! \[[^]]*\]' "$lf" 2>/dev/null | grep -o '"[A-Za-z_]*"' | tr -d '"' | sort -u)
  [ -n "$names" ] || return 0
  REFLEX_COLL=$(echo "$names" | grep -xE 'cartesian_reflex|joint_reflex' | paste -sd, -)
  REFLEX_OTHER=$(echo "$names" | grep -vxE 'cartesian_reflex|joint_reflex' | paste -sd, -)
  e=$(grep -m1 'aborted by reflex' "$lf" | grep -oE '\[[0-9]{10}\.[0-9]+\]' | head -1 | tr -d '[]')
  t=$( [ -n "$e" ] && date -d "@${e:0:14}" +%H:%M:%S.%3N 2>/dev/null || echo "?")
  [ -n "$REFLEX_COLL" ] && log "reflex: 로봇 반사 정지 (충돌 감지 $REFLEX_COLL, 처음 $t, launch.log) -> 정지 순서 뒤 종료 코드 8"
  [ -n "$REFLEX_OTHER" ] && log "reflex: 반사 정지 있음, 충돌 감지 아님 ($REFLEX_OTHER, 처음 $t) -> 종료 코드는 정지 확인 결과대로"
  return 0
}

# 정지 1/3, 2/3: 명령 인터페이스를 쥔 컨트롤러를 먼저 끄고 확인한다 (launch INT 는 그다음, 정지 3/3).
# 근거 (franka_ros2 3b50164, 읽기만 함): switch_controllers --deactivate -> controller_manager 가 명령 인터페이스를 놓음
#  -> FrankaHardwareInterface::perform_command_mode_switch (franka_hardware_interface.cpp:408-485): 남은 명령 인터페이스가
#     없어 desired = None -> active_mode_ = None, robot_->stopRobot() (:444)
#  -> Robot::stopRobot (robot.cpp:66-75): active_control_.reset() -> libfranka ~ActiveControl (active_control.cpp:23-26)
#     -> Robot::Impl::cancelMotion (robot_impl.cpp:456-478): StopMove 명령, 동작 생성기·제어기가 멈출 때까지 상태를 받음.
#  -> 그 뒤 read() 는 robot_->readOnce() (제어 없이 상태만, robot.cpp:56-64), write() 는 None 이라 아무것도 안 보냄.
# 실행 중 확인: 컨트롤러 inactive(list_controllers) + launch.log 새 오류 0줄. 로봇 모드(MOVE -> IDLE)는 끝난 뒤 bag 으로 확인.
STOP_OK=0
stop_first() {
  local ctrl=$1 before after rc st
  before=$(grep -c -i -E "$ERR_RE" "$HOST_OUT/launch.log" 2>/dev/null)
  log "정지 1/3: $ctrl 먼저 끄기 (ros2 control switch_controllers --deactivate, 정지 단계 예외)"
  $EXEC "$SRC timeout 20 ros2 control switch_controllers -c $NS/controller_manager --deactivate $ctrl >> $OUT/stop.log 2>&1"
  rc=$?
  log "정지 1/3 끝: rc=$rc"
  sleep $STOP_WAIT
  st=$($EXEC "$SRC timeout 20 ros2 control list_controllers -c $NS/controller_manager 2>&1" | tee -a "$HOST_OUT/stop.log" \
       | sed 's/\x1b\[[0-9;]*m//g' | awk -v c="$ctrl" '$1==c{print $NF}')
  after=$(grep -c -i -E "$ERR_RE" "$HOST_OUT/launch.log" 2>/dev/null)
  if [ "$rc" = 0 ] && [ "$st" = inactive ] && [ "$after" = "$before" ]; then
    STOP_OK=1; log "정지 2/3: 확인됨 ($ctrl $st, launch.log 새 오류 0줄)"
  else
    STOP_OK=0; log "정지 2/3: 확인 안 됨 (rc=$rc, 상태=${st:-?}, launch.log 새 오류 $((after - before))줄) -> 그래도 launch INT 로 끝낸다"
  fi
}

# 끝난 뒤(bag 닫힌 뒤) 로봇 모드 확인: 마지막 MOVE(2) 줄, 그 뒤 IDLE(1) 줄 수, 오류 필드. robot_state 가 없으면(가짜) 건너뜀.
robot_mode_check() {
  [ -d "$HOST_OUT/$BAGNAME" ] || return 0
  python3 -I - "$HOST_OUT/$BAGNAME" <<'PYEOF' 2>&1 | tee -a "$HOST_OUT/run.log"
import sys, os, datetime
sys.path.insert(0, os.path.expanduser('~/franka_ws/run'))
import analyze_step3 as A, sqlite3, pathlib
# (2026-11-20 대기 줄이기 1) bag 전체(약 23 s) 대신 robot_state 마지막 10 s 만 읽는다 (약 3.5 s).
# 그 앞 구간의 오류는 launch.log 오류 grep 과 analyze_step3.py 판정이 본다.
rs = []
for f in sorted(pathlib.Path(sys.argv[1]).glob('*.db3')):
    con = sqlite3.connect(f.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)
    row = con.execute('select id, type from topics where name=?', (A.RS,)).fetchone()
    if row:
        tmax = con.execute('select max(timestamp) from messages where topic_id=?', (row[0],)).fetchone()[0] or 0
        rs += [(ts * 1e-9, A.decode(row[1], bytes(d))) for ts, d in con.execute(
            'select timestamp, data from messages where topic_id=? and timestamp>? order by timestamp', (row[0], tmax - 10_000_000_000))]
    con.close()
if not rs:
    print('[로봇 모드] robot_state 없음 (가짜 하드웨어) -> 건너뜀'); sys.exit(0)
f = lambda x: datetime.datetime.fromtimestamp(x).strftime('%H:%M:%S.%f')[:-3]
hdr = [m['header']['stamp']['sec'] + m['header']['stamp']['nanosec'] * 1e-9 for _, m in rs]
mode = [m['robot_mode'] for _, m in rs]
last_move = max((i for i, x in enumerate(mode) if x == 2), default=None)
idle_after = sum(1 for x in mode[(last_move or 0) + 1:] if x == 1)
# (2026-11-20 밤) 로봇 시간(robot_state.time)이 끝에서 멈췄는지: 반사 정지·통신 끊김 뒤에는 같은 상태가 계속 나온다
rt = [m['time'] for _, m in rs]
lc = max((i for i in range(1, len(rt)) if rt[i] != rt[i - 1]), default=0)
frz = hdr[-1] - hdr[lc]
err = sorted({k for _, m in rs for k, v in list(m['current_errors'].items()) + list(m['last_motion_errors'].items()) if v})
print(f"[로봇 모드] (마지막 10 s) 마지막 MOVE {f(hdr[last_move]) if last_move is not None else '-'}, 그 뒤 IDLE {idle_after}줄, "
      f"마지막 줄 {f(hdr[-1])} mode {mode[-1]}, 오류 필드 {err or '없음'}"
      + (f", 로봇 시간 멈춤 {'≥' if lc == 0 else ''}{frz:.1f} s ({f(hdr[lc])} 부터)" if frz > 0.5 else ""))
PYEOF
}

# ---------------- ⓪ 홈에 두기 (공식 move_to_start 예제, 예제 코드·설정 그대로)
if [ "$STEP" = 0 ]; then
  log "⓪ move_to_start, 최대 $DUR s"
  CFG_ARG=""
  if [ "$FAKE" = 1 ]; then   # example.launch.py 는 설정 파일에서 robot_ip, use_fake_hardware 를 읽는다 -> 가짜 하드웨어용 복사본
    sed -e 's|^\(  robot_ip:\).*|\1 "127.0.0.1"|' -e 's|^\(  use_fake_hardware:\).*|\1 "true"|' \
      $WS/franka_ros2/franka_bringup/config/franka.config.yaml > "$HOST_OUT/robot_config_fake.yaml"
    CFG_ARG="robot_config_file:=$OUT/robot_config_fake.yaml"
  fi
  $EXEC "$SRC timeout --signal=INT --kill-after=10 $((DUR + 45)) ros2 bag record -o $OUT/$BAGNAME \
    $NS/franka_robot_state_broadcaster/robot_state > $OUT/bag.log 2>&1" &
  BAG_PID=$!
  sleep 1   # (2026-11-20 3 -> 1, 대기 줄이기 7)
  log "launch 시작 (예제 끝내기는 아래 정지 순서로, timeout $((DUR + 20)) s 는 안전망)"
  $EXEC "$SRC timeout --signal=INT --kill-after=15 $((DUR + 20)) ros2 launch franka_bringup example.launch.py \
    controller_names:=move_to_start_example_controller $CFG_ARG > $OUT/launch.log 2>&1; echo exit=\$? >> $OUT/launch.log" &
  LAUNCH_PID=$!
  STOP_CTRL=move_to_start_example_controller; SPAWNED=1   # 예제 launch 가 컨트롤러를 켠다 (신호 경로에서 먼저 끄기)
  nap $DUR
  stop_first move_to_start_example_controller
  log "정지 3/3: launch 끝내기 (INT)"
  docker exec $C bash -c "pkill -INT -f '^[^ ]*python3 [^ ]*/ros2 launch franka_bringup example.launch.py'" 2>/dev/null
  wait $LAUNCH_PID
  log "launch 종료 ($(tail -1 "$HOST_OUT/launch.log"))"
  sleep 2
  stop_bag
  # (초안, F5) 정지 2/3 확인이 안 되면 실패 코드
  [ -n "$REFLEX_COLL" ] && { log "실패: 로봇 반사 정지 reflex (충돌 감지 $REFLEX_COLL) -> 종료 코드 8"; exit 8; }
  [ "$STOP_OK" = 1 ] || { log "실패: 정지 2/3 확인 안 됨 -> 종료 코드 7"; exit 7; }
  exit 0
fi

# ---------------- ①②③ 브리지
cp "$BRIDGE_CFG" "$HOST_OUT/controllers.yaml"
overrides "$GEN" | while IFS= read -r line; do
  key=${line%%:*}
  if grep -qE "^      $key:" "$HOST_OUT/controllers.yaml"; then sed -i "s|^      $key:.*|      $line|" "$HOST_OUT/controllers.yaml"
  else echo "      $line" >> "$HOST_OUT/controllers.yaml"; fi
done
cp "$HERE/target_source.py" "$HOST_OUT/"
{ [ "$STEP" = 3 ] || [ "$STEP" = 4 ]; } && cp "$CSV_DIR/$CSVNAME" "$HOST_OUT/"
# 목표 계획은 지금 자세가 있어야 만들 수 있다. target_source.py가 보내기 전에 스스로 검사하고, 걸리면 아무것도 보내지 않는다.
log "단계 $STEP $NAME, 생성기 $GEN, 최대 $DUR s"
log "설정 덮어쓴 줄: $(overrides "$GEN" | tr '\n' ';')"
[ "$NB" = 1 ] && log "night1202 switch ON ($NB_SWITCH): overlay $NB_WS, gateway $GW_BIN$GW_EXTRA, lines: $(echo "$NB_LINES" | tr '\n' ';')"

log "bag 기록 시작"
$EXEC "$SRC timeout --signal=INT --kill-after=10 $((DUR + 45 + HOME_EXTRA)) ros2 bag record -o $OUT/$BAGNAME $BAG_TOPICS > $OUT/bag.log 2>&1" &
BAG_PID=$!
sleep 1   # (2026-11-20 3 -> 1, 대기 줄이기 7)

log "launch 시작 (끝내기는 아래 정지 순서로, timeout $((DUR + 20 + HOME_EXTRA)) s 는 안전망)"
$EXEC "$SRC timeout --signal=INT --kill-after=15 $((DUR + 20 + HOME_EXTRA)) ros2 launch franka_bringup franka.launch.py \
  robot_type:=fr3 robot_ip:=$ROBOT_IP namespace:=${NS#/} use_fake_hardware:=$USE_FAKE load_gripper:=false \
  controllers_yaml:=$OUT/controllers.yaml > $OUT/launch.log 2>&1; echo exit=\$? >> $OUT/launch.log" &
LAUNCH_PID=$!

# --home-in-bridge (2026-11-21): 브리지의 home 이동 결과를 launch.log 에서 기다린다. 0 = 도착, 1 = 실패·오류·시간 넘김.
# 브리지 줄: "home: moving to home pose (...)", "home arrived: ...", "home failed: ...". 이동 중 launch.log 에 새 오류 낱말
# (ERR_RE: reflex, aborted, ...)이 나오면 실패로 본다(반사 정지는 끝난 뒤 reflex_check 가 8 로 바꾼다).
home_wait() {
  local end before n line mv=0
  before=$(grep -c -i -E "$ERR_RE" "$HOST_OUT/launch.log" 2>/dev/null)
  end=$(( $(date +%s) + HOME_WAIT ))
  while [ "$(date +%s)" -lt "$end" ]; do
    line=$(grep -m1 -E "\]: home (arrived|failed): " "$HOST_OUT/launch.log" 2>/dev/null | sed 's/\x1b\[[0-9;]*m//g')
    if [ "$mv" = 0 ] && grep -q "\]: home: moving" "$HOST_OUT/launch.log" 2>/dev/null; then
      mv=1; log "home 이동 시작 ($(grep -m1 "home: moving" "$HOST_OUT/launch.log" | sed 's/\x1b\[[0-9;]*m//g; s/.*home: moving to home pose (//; s/)$//'))"
    fi
    case $line in
      *"home arrived"*) log "home 도착 (${line#*home arrived: })"; return 0;;
      *"home failed"*) log "home 이동 실패 (${line#*home failed: })"; return 1;;
    esac
    n=$(grep -c -i -E "$ERR_RE" "$HOST_OUT/launch.log" 2>/dev/null)
    if [ "$n" != "$before" ]; then
      log "home 이동 중 launch.log 새 오류 $((n - before))줄: $(grep -i -E "$ERR_RE" "$HOST_OUT/launch.log" | tail -1 | sed 's/\x1b\[[0-9;]*m//g' | cut -c1-200)"
      return 1
    fi
    nap 0.2
  done
  log "home 도착 줄이 $HOME_WAIT s 안에 없음"
  return 1
}

# 호스트 ps 기록: 실행 중 1 s마다 하던 것을 시작과 끝 한 번씩으로 줄임 (2026-11-19 밤). 스레드별(-L)로 남긴다.
ps_snapshot() {
  { echo "### $1 $(date +%H:%M:%S.%N | cut -c1-12)"; ps -eLo pid,tid,cls,rtprio,pri,pcpu,etime,comm --sort=-pcpu | head -25; } >> "$HOST_OUT/ps_snapshots.txt" 2>&1
}

# (2026-11-20 대기 줄이기 3) 고정 12 s 대신: launch.log 에 브로드캐스터 켜짐 줄이 나온 뒤 1 s (launch 시작부터 최대 12 s).
# 실물은 franka_robot_state_broadcaster, 가짜(그 브로드캐스터 없음)는 joint_state_broadcaster 줄을 본다.
BC=franka_robot_state_broadcaster; [ "$FAKE" = 1 ] && BC=joint_state_broadcaster
W_END=$(( $(date +%s%N) / 1000000 + 11000 )); BC_OK=0
while [ $(( $(date +%s%N) / 1000000 )) -lt $W_END ]; do
  grep -q "Configured and activated .*$BC" "$HOST_OUT/launch.log" 2>/dev/null && { BC_OK=1; break; }
  sleep 0.2
done
sleep 1
log "브로드캐스터 $( [ "$BC_OK" = 1 ] && echo "켜짐 확인 ($BC)" || echo "켜짐 줄 없음 -> 12 s 기다림으로 진행")"
log "컨트롤러 켜기 (spawner, 한 번만)"
STOP_CTRL=$CTRL
if $EXEC "$SRC ros2 run controller_manager spawner $CTRL -c $NS/controller_manager --controller-manager-timeout 30 >> $OUT/spawner.log 2>&1"; then
  SPAWNED=1
  log "컨트롤러 켜짐"
  ps_snapshot start
  if [ "$STEP" = 2 ]; then
    $EXEC "$SRC cd $OUT && python3 target_source.py roundtrip --ns $NS --out $OUT --budget $((DUR - 20)) > $OUT/target.log 2>&1"
    log "목표 보내기 끝: $(tail -1 "$HOST_OUT/target.log")"
  elif [ "$STEP" = 3 ]; then
    $EXEC "$SRC cd $OUT && python3 target_source.py replay --ns $NS --out $OUT --csv $OUT/$CSVNAME --budget $((DUR - 20)) > $OUT/target.log 2>&1"
    log "목표 보내기 끝: $(tail -1 "$HOST_OUT/target.log")"
  elif [ "$STEP" = 4 ]; then
    log "④ 끊는 곳 $CUT = CSV 줄 $(cut_row $CUT)"
    $EXEC "$SRC cd $OUT && python3 target_source.py replay --ns $NS --out $OUT --csv $OUT/$CSVNAME --cut-at $(cut_row $CUT) --budget $((DUR - 20)) > $OUT/target.log 2>&1"
    log "목표 보내기 끝: $(tail -2 "$HOST_OUT/target.log" | tr '\n' ' ')"
    sleep 2   # 끊긴 뒤 감속·정지와 그 뒤 정지 상태를 더 기록 (아래 3 s 와 합쳐 5 s)
  elif [ "$STEP" = 5 ]; then
    # ⑤ live: 게이트웨이를 띄우고 네트워크에서 오는 목표만 받는다 (c6 T2 와 같은 프로필, 결과 폴더 안에 만든다)
    WIRED_IP=$(ip -4 -o addr show dev $WIRED_IF | awk '{print $4}' | cut -d/ -f1 | head -1)
    $WS/profiles/make_t2_profiles.sh "$WIRED_IP" "$MAIN_IP" "$HOST_OUT/profiles" >/dev/null \
      && log "게이트웨이 프로필: profiles/ (유선 $WIRED_IF=$WIRED_IP, 메인 PC $MAIN_IP)"
    # (night1130) e2e echo recorder: domain 42 with the net tools profile (wired card + 127.0.0.1 only), like traj_sender.py
    if [ "$E2E" = 1 ]; then
      if [ -f "$HOST_OUT/profiles/fastdds_c6_net_tools.xml" ]; then
        E2E_BAG=e2e_echo_bag_$(date +%H%M%S)
        docker exec -e ROS_LOCALHOST_ONLY=0 -e ROS_DOMAIN_ID=42 -e FASTRTPS_DEFAULT_PROFILES_FILE=$OUT/profiles/fastdds_c6_net_tools.xml $C \
          bash -c "$SRC timeout --signal=INT --kill-after=10 $((DUR + 45 + HOME_EXTRA)) ros2 bag record -o $OUT/$E2E_BAG $E2E_TOPIC > $OUT/e2e_echo_bag.log 2>&1" </dev/null &
        E2E_PID=$!
        log "e2e echo bag start ($E2E_SRC): $E2E_TOPIC domain 42 -> $E2E_BAG"
      else
        log "e2e echo: profiles/fastdds_c6_net_tools.xml missing -> echo not recorded"
      fi
    fi
    log "게이트웨이 시작 (taskset -c $GW_CPUS, 보통 우선순위)"
    docker exec -e C6_FASTDDS_XML=$OUT/profiles/fastdds_c6_gateway.xml -e C6_CTRL_DOMAIN=41 -e C6_NET_DOMAIN=42 -e C6_NET_IFACE=$WIRED_IF $C \
      bash -c "$SRC unset FASTRTPS_DEFAULT_PROFILES_FILE ROS_LOCALHOST_ONLY ROS_DOMAIN_ID; \
      exec taskset -c $GW_CPUS $GW_BIN --ros-args -p log_csv:=$OUT/gw_live.csv$GW_EXTRA $( [ -n "$IDLE_END" ] && echo "-p progress_file:=$OUT/gw_progress.txt" ) \
      > $OUT/gw_live.log 2>&1" >/dev/null 2>&1 </dev/null &
    sleep 3
    # --home-in-bridge: 브리지는 켜지자마자 home 으로 가고 있다(게이트웨이 켜기와 겹침). 도착을 본 뒤에 "목표 기다림".
    # 게이트웨이가 뜨지 않았어도 home 결과를 먼저 기다린다(움직이는 중에 끄지 않게).
    if [ "$HOME_BR" = 1 ] && ! home_wait; then
      HOME_FAIL=1; log "home 이동 실패 -> 목표를 기다리지 않고 정지 순서 (끝난 뒤 종료 코드 9, 충돌 감지 반사면 8)"
    fi
    if [ "${HOME_FAIL:-0}" = 1 ]; then
      :   # home 실패: 목표를 기다리지 않는다
    elif docker exec $C pgrep -f c6_gateway_node >/dev/null 2>&1 && grep -q transports "$HOST_OUT/gw_live.log" 2>/dev/null; then
      log "게이트웨이 떴음: $(grep -o 'ctrl domain.*' "$HOST_OUT/gw_live.log" | sed 's/\x1b\[[0-9;]*m//g' | head -1)"
      docker exec $C bash -c 'P=$(pgrep -f c6_gateway_node | head -1); for t in /proc/$P/task/*; do grep -h Cpus_allowed_list $t/status; done | sort | uniq -c; ps -L -o cls= -p $P | sort | uniq -c' \
        | sed 's/^/    게이트웨이 스레드: /' | tee -a "$HOST_OUT/run.log"
      log "목표 기다림 (메인 PC -> 도메인 42 /mpc/joint_trajectory), $((DUR - LIVE_STARTUP)) s$( [ -n "$IDLE_END" ] && echo ", 첫 목표 뒤 ${IDLE_END} s 동안 새 목표가 없으면 끝냄" )"
      if [ -z "$IDLE_END" ]; then
        nap $((DUR - LIVE_STARTUP))
      else
        # 게이트웨이 진행 파일(1초마다 "시각 받은수 넘긴수")로 받은 수가 늘었는지 본다. 0.5 s 간격.
        W_END=$(( $(date +%s) + DUR - LIVE_STARTUP )); LAST_N=0; LAST_CHG=0; FIRST=0
        while [ "$(date +%s)" -lt "$W_END" ]; do
          N=$(awk '{printf "%d", $2}' "$HOST_OUT/gw_progress.txt" 2>/dev/null); N=${N:-0}
          NOW=$(date +%s)
          if [ "$N" -gt "$LAST_N" ]; then
            [ "$FIRST" = 0 ] && { FIRST=1; log "첫 목표 받음 (게이트웨이 받은 수 $N)"; }
            LAST_N=$N; LAST_CHG=$NOW
          elif [ "$FIRST" = 1 ] && [ $((NOW - LAST_CHG)) -ge "$IDLE_END" ]; then
            log "새 목표 없음 ${IDLE_END} s (게이트웨이 받은 수 $LAST_N) -> 대기 끝"
            break
          fi
          sleep 0.5
        done
        [ "$FIRST" = 0 ] && log "대기 시간 안에 목표가 오지 않음 -> --duration 으로 끝냄"
        # (초안, F6) 대기 끝에 목표가 아직 오고 있으면 움직이는 중에 브리지를 끄게 된다 -> 경고를 남긴다
        if [ "$FIRST" = 1 ] && [ $(( $(date +%s) - LAST_CHG )) -lt "$IDLE_END" ]; then
          log "경고: 대기 시간이 끝났는데 목표가 아직 오는 중 (마지막 증가 $(( $(date +%s) - LAST_CHG )) s 전) -> 움직이는 중에 정지할 수 있음"
        fi
      fi
    else
      log "게이트웨이가 뜨지 않음 (gw_live.log 참고) -> 기다리지 않고 정지 순서 (끝난 뒤 종료 코드 5)"
      GW_FAIL=1
    fi
  fi
  # 목표가 멈췄으므로 브리지가 0.1 s 뒤 멈춤 상태로 감속한다. ①은 남은 시간 동안 그대로 유지만 한다.
  sleep 1   # (2026-11-20 3 -> 1, 대기 줄이기 6. 브리지는 0.1 s 뒤 멈춤, 감속 약 0.13 s, --bridge-smooth 면 약 0.13 s 더)
  [ "$STEP" = 1 ] && nap $((DUR - 20))
  ps_snapshot end
  stop_first $CTRL
else
  log "spawner 실패 -> 목표를 보내지 않고 끝냄 ($OUT/spawner.log 참고, 끝난 뒤 종료 코드 6)"
  SPAWN_FAIL=1
fi

log "정지 3/3: launch 끝내기 (INT)"
docker exec $C bash -c "pkill -INT -f '^[^ ]*python3 [^ ]*/ros2 launch franka_bringup franka.launch.py'" 2>/dev/null
wait $LAUNCH_PID
log "launch 종료 ($(tail -1 "$HOST_OUT/launch.log"))"
if [ "$STEP" = 5 ] && docker exec $C pgrep -f c6_gateway_node >/dev/null 2>&1; then
  log "게이트웨이 끝내기 (INT, launch 뒤)"
  docker exec $C bash -c "pkill -INT -f c6_gateway_node"
  for i in $(seq 1 20); do docker exec $C pgrep -f c6_gateway_node >/dev/null 2>&1 || break; sleep 0.25; done
  docker exec $C pgrep -f c6_gateway_node >/dev/null 2>&1 && log "게이트웨이가 5 s 안에 끝나지 않음" \
    || log "게이트웨이 종료 (받은 목표 $(grep -h targets_received "$HOST_OUT/gw_live.csv.summary.txt" 2>/dev/null | cut -d= -f2), 넘김 $(grep -h '^forwarded' "$HOST_OUT/gw_live.csv.summary.txt" 2>/dev/null | cut -d= -f2))"
  docker exec -e ROS_DOMAIN_ID=42 $C bash -c "$SRC ros2 daemon stop" >/dev/null 2>&1
fi
sleep 1   # (2026-11-20 2 -> 1, 대기 줄이기 6)
stop_bag
# 게이트웨이가 뜨지 않아 끝난 ⑤는 정지 순서를 다 돈 뒤 실패 코드로 끝낸다 (2026-11-20 추가, 원격 실행에서 실패로 알기 위해)
if [ "${GW_FAIL:-0}" = 1 ]; then log "실패: 게이트웨이가 뜨지 않았음 -> 종료 코드 5"; exit 5; fi
# 제어기를 켜지 못한 ①–⑤는 launch 를 끝낸 뒤 실패 코드로 끝낸다 (2026-11-20 추가)
if [ "${SPAWN_FAIL:-0}" = 1 ]; then log "실패: 제어기를 켜지 못했음 (spawner) -> 종료 코드 6"; exit 6; fi
# (초안, F5) 정지 2/3 확인이 안 되면 실패 코드 (정지 순서는 이미 다 돎)
# (2026-11-20 밤) 충돌 감지 반사 정지는 7 대신 8 (정지 순서는 이미 다 돎)
if [ -n "$REFLEX_COLL" ]; then log "실패: 로봇 반사 정지 reflex (충돌 감지 $REFLEX_COLL) -> 종료 코드 8"; exit 8; fi
# (2026-11-21) --home-in-bridge 에서 home 이동 실패 (정지 순서는 이미 다 돎)
if [ "${HOME_FAIL:-0}" = 1 ]; then log "실패: home 이동 실패 (--home-in-bridge) -> 종료 코드 9"; exit 9; fi
if [ "$STOP_OK" != 1 ]; then log "실패: 정지 2/3 확인 안 됨 -> 종료 코드 7"; exit 7; fi
