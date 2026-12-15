# 제어 PC 코드·사용법 안내서

2026-11-20 새벽에 실제 파일을 읽고 썼다. 제어 PC = 로봇(FR3)에 붙은 PC(realtime 커널, 컨테이너 `franka_ros2`).
메인 PC = MPC를 돌리는 PC(<MAIN_PC>). 실물 실행은 사용자가 하고, 이 문서는 무엇이 어디에 있고 어떻게 도는지만 적는다.

## 1. 전체 그림

```
메인 PC (MPC, 60 Hz)
  │  /mpc/joint_trajectory  (JointTrajectory, points[0] 의 각도 7개)     도메인 42, 공유기, 유선
  ▼
c6 게이트웨이  (제어 PC, 컨테이너 안 보통 프로세스, taskset -c 0-10,12-15)
  │  /NS_1/mpc_target_controller/target  (Float64MultiArray 7개)          도메인 41, 127.0.0.1 + 공유 메모리
  │  (반대 방향) /NS_1/franka/joint_states → /c6/joint_states (1 kHz)      도메인 41 → 42
  ▼
fr3_mpc_bridge  mpc_target_controller  (ros2_control 컨트롤러, 1 kHz)
  │  위치 명령 인터페이스 (fr3_jointN/position), 목표 사이를 Ruckig 로 1 ms 마다 잇는다
  ▼
franka_hardware  (Robot::writeOnceJointPositions, 저역 필터·속도 제한 꺼짐)
  │  libfranka startJointPositionControl(kJointImpedance)
  ▼
FR3  (로봇 안의 관절 임피던스 제어기가 q_c 를 따라간다)   eno1 <CTRL_PC_ROBOT_NET> ↔ <ROBOT_IP>
```

- 브리지와 franka 런치는 도메인 41, `ROS_LOCALHOST_ONLY=1` 이다. 네트워크에는 게이트웨이만 나간다(도메인 42, 유선 카드만).
- 게이트웨이는 rclcpp 컨텍스트 두 개(제어 쪽, 네트워크 쪽)를 한 프로세스에 둔다. 한 참여자로는 127.0.0.1 광고가 빠져
  브리지를 못 찾았기 때문이다(`c6/T1_REPORT.md`).
- 목표가 0.1 s 안 오면 브리지는 한계 안에서 감속해 그 자리에 선다(멈춤 상태). 다시 오면 그 자리에서 이어 간다.
- 위 줄은 목표만 받는 경우다. 계획 모드(`BRIDGE_PLAN_ON`, 공식 설정)에서는 그 앞에 한 단계가 더 있다. 마지막 계획을 받은 뒤 50 ms에 목표가 그 계획의 첫 점(속도 0)으로 바뀐다. 로봇은 이미 그 점을 지나 있어 그쪽으로 조금 되돌아간 뒤, 0.1 s에 멈춤 상태가 되어 감속해 선다.

## 2. 파일 지도 (지금 쓰는 것)

| 파일 | 하는 일 |
|---|---|
| `~/franka_ws/run/run_real_step3.sh` | 실물·가짜 실행 스크립트. 단계 ⓪-⑤, 사전 점검, 정지 순서, 결과 폴더 |
| `real_step3/analyze_step3.py` | 판정: 위반 0, Franka 오류 0, 성공률. 로봇 시간 건너뜀·Ruckig 오류는 경고 |
| `real_step3/analyze_step4.py` | ④ 끊김 판정 (더 간 거리, 멈춤 시간) |
| `real_step3/target_source.py` | ②③④ 목표 발행기 (60 Hz, 보내기 전 전체 검사) |
| `real_step3/README.md` | 단계별 목표, 현장 점검표(4절), 판정 기준(3절), ⑤ 사용법(9절) |
| `real_step3/SHUTDOWN_DOMAIN41.md` | 정지 순서의 근거 (컨트롤러 먼저 끄고 launch INT) |
| `real_step3_fake/analyze_step3_fake.py` | 가짜 하드웨어 판정(위반·오류만) |
| `~/franka_ws/franka_ros2/fr3_mpc_bridge/` | 브리지 패키지. `src/mpc_target_controller.cpp`, `include/fr3_mpc_bridge/ruckig_generator.hpp`, `position_interpolator.hpp`, `config/mpc_fake_controllers.yaml` |
| `~/franka_ws/src/c6_gateway/` | 게이트웨이 패키지. `src/gateway_node.cpp`, `scripts/traj_sender.py`(가짜 목표 보내기), `dds_rtt.py` |
| `profiles/make_t2_profiles.sh` | 게이트웨이·메인 PC Fast DDS 프로필 만들기 (⑤가 결과 폴더에 만든다) |
| `controller_dev/c6/T2/MAIN_PC_STEPS.md` | 메인 PC 쪽 설정 |
| `controller_dev/c6/*_REPORT.md` | T1b, T2, T3, 실물 ⑤(REAL5) 결과 |
| `controller_dev/ruckig/REPORT.md` | Ruckig 4구간 조준을 고른 근거 |
| `controller_dev/ruckig/offline/` | 오프라인 재계산 도구. 소음 대책은 `FILTER_RESIM.md` |
| `controller_dev/skip_diag/REPORT.md` | 명령 건너뜀 원인(eno1 ksoftirqd) |
| `controller_dev/fr3_limits_source.md` | FR3 한계 값의 출처 |

결과: `~/franka_ws/franka_ros2/_real_results/<세션>/<단계>_<이름>_<생성기>/` (가짜는 `_real_results_fake/`).
컨테이너 안에서는 같은 폴더가 `/ros2_ws/src/_real_results...` 이다.

**쓰지 않음 (지우지 않고 둔 것)**
- `real_step3/backup_*` (15 개, 스크립트·README 고치기 전 사본), `real_step3/rejudge_*`
- `controller_dev/real_live/` (⑤를 run_real_step3.sh 에 넣기 전 별도 스크립트 초안, 실행한 적 없음)
- `controller_dev/c6/backup_*`, `c6/T2/T2_PREP.before_cleanup_2320.md`, `c6/T2/fastdds_c6_ctrl_default.xml`(방식 B, 참고용)
- `controller_dev/ruckig/backup_*`, `controller_dev/*.v1_bak`, `*_bak`, `skip_diag/run_real_step3.orig_copy.sh`
- `controller_dev/jtc/` (JTC 평가, 제외함), `pos_mode/`, `export_mpc_cmd/` 는 지난 실험

## 3. 코드 읽는 순서

1. **브리지 한 주기** `mpc_target_controller.cpp` `update()` (78행부터)
   - dt: 실물은 로봇 시각 차이(`use_robot_time: true`), 가짜는 고정 1 ms.
   - `readState()` → (켠 뒤 첫 주기) `initFromRobotQd()` → `updateReference()` → `computePosition()` → `writeCommand()` → `publishDebug()`.
2. **목표 받기와 끊김** `updateReference()` (193행)
   - `targetCallback()` 이 실시간 버퍼에 넣은 목표를 try-lock 으로 읽는다. 새 번호면 관절 한계 안쪽으로 자르고 `new_target_`.
   - `target_timeout`(0.1 s) 넘게 안 오면 `holding_ = true` (멈춤 상태). NaN 상태가 10 주기 이어져도 멈춤 상태.
3. **Ruckig 4구간 조준** `ruckig_generator.hpp`
   - `setTarget()`: 목표 속도 = (이번 목표 - 이전 목표) / (n T). 멈춤 뒤 첫 목표는 0.
   - `step()`: 목표 직선 `goal + v (s - T)` 위에서 도착 뒤 4 주기(66.7 ms) 지점을 조준한다. 도착 시각을 고정하려고
     `minimum_duration` 을 매 주기 줄인다. 다음 목표가 오면 조준점이 바뀌므로 먼 지점에는 가지 않는다.
   - 멈춤: 속도 인터페이스, 목표 속도 0 → 한계 안에서 감속.
   - 계산 실패(-111 등): 그 주기만 속도 인터페이스로 감속하고 센다(`n_errors`, 끌 때 로그).
4. **첫 명령 q_d** `initFromRobotQd()` (142행): 켠 뒤 첫 주기에 robot_state 의 q_d 로 생성기를 시작한다. 측정 각도로 시작하면
   수 µrad 계단이 저크 비율 0.9 를 만들었다.
5. **게이트웨이** `gateway_node.cpp`: 네트워크 쪽 `onTarget()` 이 이름 순서를 맞춰 `points[0].positions` 를 제어 쪽으로 발행한다.
   제어 쪽 `onState()` 는 joint_states 를 네트워크로 다시 낸다. CSV(`log_csv`)는 끝날 때 한 번에 쓴다.
   `progress_file` 을 주면 1 초마다 `시각 받은수 넘긴수` 를 쓴다(⑤ `--end-after-idle` 이 읽음).
6. **franka_hardware** `franka_hardware/src/robot.cpp` `writeOnceJointPositions()`: 저역 필터·속도 제한은 기본 꺼짐.
   컨트롤러를 끄면 `perform_command_mode_switch` → `stopRobot()` → libfranka StopMove 로 제어 모드가 정상 종료된다.

## 4. 사용법

### 실행 전 점검 (사람)
- Desk: 오류 없음, 브레이크 풀림, FCI 켜짐. 충돌 기준·안전 설정은 바꾸지 않는다.
- 비상정지 버튼이 손 닿는 곳에 있다. 실행 중 손을 올려 둔다. 로봇 주변에 사람·물건이 없다.
- 로봇 랜선(eno1)이 꽂혀 있다. ⑤는 공유기 쪽 USB 랜카드(`<CTRL_WIRED_IF>`, <CTRL_PC>)도 꽂혀 있다.
- 재부팅 뒤에는 eno1 ksoftirqd 를 SCHED_FIFO 로 다시 맞춘다: `sudo systemctl restart franka-net-rt.service` (사용자가 실행).

### 스크립트가 스스로 하는 점검 (어긋나면 코드 3)
realtime 커널, 컨테이너 실행 중, 컨테이너 안 ROS 프로세스 0, 로봇 ping(가짜는 무응답이어야 함), eno1 인터럽트 CPU 의
ksoftirqd 가 SCHED_FIFO, (⑤) 유선 카드 주소와 메인 PC 경로. 결과 폴더가 이미 있으면 코드 2.

### 단계
| 단계 | 명령 | 하는 일 |
|---|---|---|
| ⓪ 홈 | `run_real_step3.sh --execute 0` | 공식 move_to_start 예제(토크 PD)로 홈에 둔다. 15 s |
| ① 유지 | `--execute 1 --generator ruckig` | 목표 없이 켠 자세 유지. 30 s |
| ② 왕복 | `--execute 2 --generator ruckig` | 7 관절 4.5 도 왕복 2 번. 70 s |
| ③ 재생 | `--execute 3` | 기록 첫 자세로 0.15 rad/s 이하로 다가가 재생하고 돌아온다. 100 s |
| ④ 끊김 | `--execute 4 --cut B` 다음 `--cut A` | ③ 재생 중 보내기를 멈춘다. 각 ④ 앞에 ⓪ |
| ⑤ live | `--execute 5 --duration 300 [--end-after-idle 5]` | 게이트웨이를 띄우고 메인 PC 목표를 받는다 |

- 인자 없이 실행하면 계획만 출력한다. 실행하면 계획 → 자동 점검 → "시작" 입력 → 실행 순서다.
- `--session <이름>`: 결과 상위 폴더 이름(기본 `<날짜>_step3`). ⓪과 ⑤를 같은 세션으로 두면 보기 쉽다.
- `--fake`: 가짜 하드웨어(로봇 ping 이 응답하면 거부, 로봇 랜선을 뺀다). ⑤ 가짜 점검은 "목표 기다림" 줄이 나온 뒤 이 PC 에서
  `traj_sender.py` 로 도메인 42 에 목표를 보낸다. O = 컨테이너 안 결과 폴더(`/ros2_ws/src/_real_results_fake/<세션>/5_live_ruckig`):
  ```bash
  docker exec -e ROS_LOCALHOST_ONLY=0 -e ROS_DOMAIN_ID=42 -e FASTRTPS_DEFAULT_PROFILES_FILE=$O/profiles/fastdds_c6_net_tools.xml franka_ros2 \
    bash -c "source /opt/ros/humble/setup.bash; source /ros2_ws/install/setup.bash; \
    python3 /ros2_ws/src/c6_gateway/scripts/traj_sender.py settle --mode gateway --record $O/<기록>.npz --out $O/sender"
  # 이어서 replay ... --key sent_q --label <이름>  (기록: controller_dev/jtc/mpc_traj_export/real_prep1/mpc_traj_export/slowc_acc10/*.npz)
  ```
- ⑤ 시간: `--duration` S 는 launch 전체. 목표 대기는 S - 25 s. `--end-after-idle N` 이면 첫 목표 뒤 N 초 새 목표가 없을 때 끝낸다.
  대기가 끝날 때 목표가 아직 오고 있으면 브리지를 움직이는 중에 끈다. 메인 PC 는 대기 안에 먼저 끝내야 한다.
- 정지 순서(모든 단계): 정지 1/3 `switch_controllers --deactivate` → 2/3 inactive·새 오류 0 확인 → 3/3 launch INT →
  (⑤) 게이트웨이 INT → bag 종료 → 남은 프로세스 확인 → `끝. 결과: <경로>`.

### 2026-11-20 에 바뀐 것 (한눈에)
| 무엇 | 지금 | 근거·백업 |
|---|---|---|
| 대기 줄이기 | bag → launch 1 s, launch 뒤 고정 12 s 대신 브로드캐스터 켜짐 줄(`Configured and activated ...broadcaster`) + 1 s(최대 12 s), ⑤ 목표 멈춘 뒤 1 s, bag 닫기 전 1 s. 가짜 ⑤: 시작 → "목표 기다림" 19.5 → 8.0 s, 목표 끝 → "끝. 결과" 13 → 9.6 s | README 11절, `backup_20261120_172346_before_noiseA/` |
| 로봇 모드 확인 | bag 전체 대신 robot_state **마지막 10 s** 만 읽음(실물 약 23 → 3.4 s). run.log 줄: `[로봇 모드] (마지막 10 s) 마지막 MOVE …, 그 뒤 IDLE N줄, 마지막 줄 … mode M, 오류 필드 …`. 밤에 끝에 `, 로봇 시간 멈춤 X s (HH:MM:SS 부터)` 를 덧붙임(0.5 s 넘을 때만, 반사 정지 뒤 모양) | 정상 실물은 `IDLE` 수천 줄, `mode 1` |
| `--bridge-smooth` (③⑤) | 브리지 `ruckig_velocity_fit: 4` + `ruckig_post_filter: 14` (소음 대책 A). 30 Hz 위 명령 가속도 약 -90 %, 지연 +13-15 ms, 정지(마지막 목표 → 명령 속도 0) 115 → 140 ms | `ruckig/offline/noise_1120/NOISE_FIX_1120.md` |
| 느린 모드 `--vel-scale` | 0.12 → 0.30 (대책 B, 가속도 4.0·저크 4000 그대로). 메인 PC real_run.sh 가 `--smooth=V` 에 맞춰 0.30-0.90 사이 값을 넘긴다(182324 는 0.85). 제어 PC 는 받은 값을 그대로 쓴다 | 같은 문서 |
| Ruckig 저크 튐 수정 | `ruckig_generator.hpp` 대체 경로: 연속 -111 실패 때 두 번째 대체 입력이 캐시와 같아 Ruckig 가 다시 계산하지 않고 2 dt 를 건너뛰던 것(속도 2 배 한 주기, 가속도 약 250 rad/s²) → `otg_.reset()` 뒤 update. 빌드함. 가짜 (c) Ruckig 오류 0, 위반 0 | `backup_20261120_173709_before_resetfix/`, NOISE_FIX_1120.md |
| 종료 코드 7 | 정지 2/3 확인 안 됨(정지 순서는 다 돎). 5, 6, 8 이 먼저 | README 10절 |
| 종료 코드 8 (밤) | 로봇 반사 정지·충돌 감지(`cartesian_reflex`, `joint_reflex`). run.log `reflex:` 줄, exit 파일 끝 ` reflex(<이름>)`. 다른 반사 이름은 `reflex: … 충돌 감지 아님` 줄만, 코드 그대로 | `real_step3/backup_20261120_220554_before_reflex/` |
| 종료 코드 12 | **이 PC 스크립트에는 없다.** 메인 PC real_run.sh 쪽 코드로 보인다(이 PC 에서 뜻을 확인하지 못함). run_real_step3.sh 의 코드는 0-8, 129/130/143 뿐 | - |

### `--home-in-bridge` (⑤ 전용, 2026-11-21, 기본 꺼짐)
- 브리지 `home_on_activate: true`. 켜지면 먼저 home(⓪ 예제 관절값 [0, -π/4, 0, -3π/4, 0, π/2, π/4])으로 Ruckig 이동:
  속도 0.4(J1-4)/0.5(J5-7) rad/s, 가속 1.0 rad/s², 저크 5 rad/s³ (⓪ 예제 speed 0.2: 0.4/0.5, 1.0, 최대 약 6.7). 모든 관절 같이 도착.
- 이동 중 목표는 브리지가 버린다(번호만 읽음). 도착 = 생성기 끝 + 측정 오차 ≤ 0.005 rad + 측정 속도 ≤ 0.02 rad/s 가 100 주기.
  이미 허용치 안이면 움직이지 않고 바로 도착. 도착 뒤 첫 목표는 "멈춘 뒤 첫 목표"(속도 0 출발).
- run.log 순서: `컨트롤러 켜짐` → 게이트웨이 시작 → `home 이동 시작 (...)`(움직일 때만) → `home 도착 (...)` → `게이트웨이 떴음` → `목표 기다림`.
- 실패(브리지 `home failed`, 이동 중 launch.log 새 오류, 40 s 안에 도착 줄 없음): 목표를 기다리지 않고 정지 순서 → 코드 9 (충돌 반사면 8).
- 옵션을 주면 launch·bag 안전망 timeout 에 40 s 를 더한다. 옵션을 안 주면 지금과 같다(계획 출력 diff 0, 가짜 확인 `home_bridge/HOME_BRIDGE.md`)
- 다른 세션이 실행 중일 때는 스크립트·브리지를 고치거나 빌드하지 않는다(bash 는 실행 중 스크립트를 읽어 가며 돈다)..

### 속도 옵션 (③·⑤ 전용)
`--vel-scale V` (0 < V ≤ 1, 기본 0.12), `--acc A` (0 < A ≤ 10, 기본 4.0), `--jerk J` (0 < J ≤ 5000, 기본 4000).
값은 항상 실수로 바꿔 쓴다(1500 → 1500.0). 빠른 실행 예: `--vel-scale 0.40 --acc 8.0 --jerk 1500`.
`--bridge-smooth` (③⑤, 2026-11-20): 브리지 `ruckig_velocity_fit 4` + `ruckig_post_filter 14` (소음 대책 A). 느린 모드 속도 상한은 `--vel-scale 0.30` (대책 B).

### 종료 코드
| 코드 | 뜻 |
|---|---|
| 0 | 정상으로 끝남 (정지 2/3 확인됨) |
| 1 | 인자 오류 (`--duration` 정수 아님·너무 짧음 포함: ⑤ ≥ 30 s, ①-④ ≥ 25 s, ⓪ ≥ 5 s) |
| 2 | 결과 폴더가 이미 있음 |
| 3 | 자동 점검에서 멈춤 (launch 전) |
| 4 | "시작" 입력이 아님 |
| 5 | ⑤ 게이트웨이가 뜨지 않음 (정지 순서는 돎) |
| 6 | 제어기를 켜지 못함 (spawner 실패, 정지 순서는 돎) |
| 7 | 정지 2/3 확인 안 됨 (정지 순서는 다 돎. 5, 6, 8 이 먼저) |
| 8 | 로봇 반사 정지, 충돌 감지 (`cartesian_reflex`/`joint_reflex`, 정지 순서는 다 돎). run.log `reflex:` 줄, exit 파일 끝 ` reflex(<이름>)`. 다른 반사 이름은 줄만 남고 코드는 그대로 |
| 9 | `--home-in-bridge` 에서 home 이동 실패 (정지 순서는 다 돎. 5, 6, 8 이 먼저, 7 보다 먼저). run.log `home 이동 실패 (...)` 줄 |
| 129 / 130 / 143 | HUP / Ctrl-C / TERM. launch 뒤면 정지 순서(1/3 → 2/3 → 3/3 → ⑤ 게이트웨이 INT → bag 종료)를 돈 뒤 이 코드로 끝남. KILL(-9)은 잡지 못함 |

- 2026-11-20 `draft_script_fixes.diff` 적용, 가짜 ⑤에서 Ctrl-C·TERM·정상 끝 확인 (README 10절).

- 실행 모드에서는 끝날 때마다 `<결과>/<세션>/exit_<단계>.txt` 에 `EXIT=<코드> <시각> <결과 폴더>` 한 줄을 쓴다
  (이미 있으면 `exit_<단계>_<시각>.txt`). 원격에서는 이 파일과 run.log 의 `목표 기다림`, `끝. 결과:` 줄을 읽는다.

### 원격 실행 (tmux)
- 메인 PC 에서 ssh 로 제어 PC 에 들어가 **tmux 세션 안에서** 스크립트를 띄운다. ssh 가 끊겨도 스크립트가 HUP 을 받지 않게 하려는 것이다.
  ```bash
  ssh <CTRL_USER>@<CTRL_PC>
  tmux new -s run5
  cd ~/franka_ws/run && ./run_real_step3.sh --execute 5 --duration 300 --end-after-idle 5 --confirmed --session <날짜시각>_live
  # Ctrl-b d 로 빠져나오고, 결과는 run.log 와 exit_5.txt 로 본다
  ```
- `--confirmed` 는 "시작" 입력만 건너뛴다. 현장 점검표 확인은 원격 사용자 책임이다.
- 메인 PC 쪽 실행 도구(real_run.sh)는 메인 PC 에 있다. 이 PC 에는 그 파일이 없다.

## 5. 자주 만난 문제

| 문제 | 원인 | 대처 |
|---|---|---|
| 명령 건너뜀 (로봇 시간 간격 6-7 ms) | eno1 수신 처리가 그 CPU 의 ksoftirqd(보통 우선순위)로 가서 로봇 패킷이 기다림 | ksoftirqd 를 SCHED_FIFO 로(`franka-net-rt.service`). 스크립트가 시작 전에 확인. 재부팅 뒤 다시 |
| 정지 과정 reflex (`communication_constraints_violation`, ④ B) | launch INT 만 보내면 1 kHz 루프가 먼저 멈추고 broadcaster 를 끄는 약 31 ms 동안 로봇이 아직 제어 모드라 명령을 기다렸다(경계 시간, 날 때도 안 날 때도 있음) | 정지 순서: 컨트롤러 먼저 deactivate(StopMove 로 정상 종료) → 확인 → launch INT (`SHUTDOWN_DOMAIN41.md`) |
| "Could not initialize the controller" | 파라미터를 정수로 씀(`position_max_jerk: 1500`). 제어기는 double 로 선언 | 스크립트가 옵션 값을 실수로 바꾼다. 설정 파일을 손으로 고칠 때도 `.0` 을 붙인다 |
| 게이트웨이가 뜨지 않음 (종료 코드 5) | 유선 USB 랜카드가 빠짐 → 주소 없음 | ⑤ 사전 점검이 launch 전에 잡는다(코드 3) |
| ssh 로 직접 실행 | 연결이 끊기면 HUP(코드 129). 11-20 수정 전에는 정지 순서를 건너뛰었다(지금은 돈다, 단 HUP 경로는 실제로 시험하지 않음). 메인 PC 세션에서 tmux 로 바꿨다 (이 PC 에는 그때 오류 기록이 남아 있지 않다) | tmux 안에서 실행 |
| 관절 소음 "드드득" | 목표마다 Ruckig 가 3-12 ms 가속도 펄스(저크 4000)로 다시 조준 → 60 Hz 계단 속도 | `--bridge-smooth` + 느린 모드 `--vel-scale 0.30` (2026-11-20 적용, `NOISE_FIX_1120.md`) |
| Ruckig -111 오류 몇 번 | 한 관절이 속도 한계 가까이에서 감속할 때 동기화 계산 실패 | 1 주기 감속 대체, 위반 0. 판정은 경고만. 연속 2 번이면 속도 2 배 튐이 있었음 → `otg_.reset()` 수정(11-20). (c) 설정에서는 0 회 |
| 사람이 닿아 멈춤, 코드 7 (11-20 182324) | 충돌 감지 반사(`cartesian_reflex`) 뒤 컨트롤러 전환이 거부됨 → 정지 2/3 확인 실패 | 밤 수정 뒤 코드 8 + `reflex:` 줄. robot_state 는 반사 정지 뒤 멈춘 상태를 계속 내므로 launch.log 로 판정 |
| 로봇 시간 건너뜀 333 ms (11-20 181842) | 정지 1/3 CLI 실행 중 robot_state·debug 발행이 333 ms 막힘(기록 누락). 성공률 1.000, 로봇은 서 있었음, 통신 손실 아님 | 판정 영향 없음 (`night/skip333/SKIP333.md`) |
| ⑤가 움직이는 중에 정지 | 대기가 끝날 때 MPC 가 아직 보냄 | MPC 를 대기 안에 먼저 끝낸다, `--end-after-idle` |

## 6. 주요 파라미터 (`mpc_target_controller`, 스크립트가 결과 폴더 복사본에 덮어씀)

| 파라미터 | 실물 값 | 뜻 |
|---|---|---|
| `command_mode` | position | 위치 명령 (torque 는 이전 방식) |
| `trajectory_generator` | ruckig | 목표 잇기: Ruckig 4구간 조준 (current = 3차 추종기) |
| `use_robot_time` | true (가짜 false) | dt 를 로봇 시각 차이로 |
| `target_period` | 0.016667 | MPC 주기 60 Hz |
| `target_timeout` | 0.1 | 이 시간 목표가 없으면 멈춤 상태 |
| `position_velocity_scale` | 느린 0.30 이상(메인 PC 가 V 에 맞춰 0.30-0.90, 11-20 전 0.12), 빠른 0.40 | 자세별 사양 속도 한계에 곱하는 값 (`--vel-scale`) |
| `position_max_acceleration` = `ruckig_max_acceleration` | 4.0 (빠른 8.0) | rad/s^2, 사양 10 |
| `position_max_jerk` = `ruckig_max_jerk` | 4000.0 (빠른 1500.0) | rad/s^3, 사양 5000 |
| `ruckig_lookahead` | 4 | 도착 뒤 몇 주기 지점을 조준하는지 (1-6) |
| `ruckig_velocity_fit` | 4 (`--bridge-smooth`, 기본 2 = 차분) | 목표 속도: 최근 N 목표 최소제곱 기울기 (2-8) |
| `ruckig_post_filter` | 14 (`--bridge-smooth`, 기본 0 = 끔) | Ruckig 명령 뒤 삼각형 이동 평균 길이(주기, 0-20). 가중치 양수라 한계 보존, 지연 약 +13 ms |
| `ruckig_target_velocity` | difference | 목표 속도: 차분 / message(14 값, 게이트웨이 `send_velocity`) |
| `bad_state_stop_cycles` | 10 | 상태 NaN 이 이만큼 이어지면 멈춤 |
| `initial_command_from_q_d` | true | 첫 명령을 로봇 q_d 에서 |
| `debug_publish_every_n` | 10 | debug 토픽 주기 (10 ms) |
| `position_limit_margin` | 0.1 | 사양 관절 한계에서 이만큼 안쪽으로 목표를 자름 |

게이트웨이 환경 변수: `C6_FASTDDS_XML`, `C6_CTRL_DOMAIN=41`, `C6_NET_DOMAIN=42`, `C6_NET_IFACE=<CTRL_WIRED_IF>`.
파라미터: `log_csv`, `progress_file`, `send_velocity`(false), `joint_names`.
