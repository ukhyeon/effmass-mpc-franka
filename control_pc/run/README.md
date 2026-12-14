# 실물 3단계 준비물 (초안, 실행하지 않음)

작성 2026-11-19. 같은 날 사용자 결정을 반영했다(7절). 이 폴더의 파일은 아직 실물에서 한 번도 실행하지 않았다.
확인한 것은 셸 문법 검사(`bash -n`), 파이썬 컴파일 검사(`py_compile`), 목표 계획·검사 함수를 ROS 없이 따로 불러 본 것,
그리고 **③을 가짜 하드웨어에서 같은 순서로 돌린 리허설**(8절, 별도 스크립트 `run_fake/`)이다.
갱신 2026-11-19 밤: ③ 생성기를 ruckig로 정함, 파라미터 이름을 실제 코드에 맞춤, NaN 처리 수정 반영(8절).
바꾸기 전 사본: `backup_20261119_before_ruckig/`.

| 파일 | 내용 |
|---|---|
| `run_real_step3.sh` | 실행 스크립트. 인자가 없으면 할 일만 출력한다. `--execute <단계>`를 줘야 실행하고, 그때도 터미널에 "시작"을 입력해야 진행한다 |
| `target_source.py` | 목표 발행기(컨테이너 안에서 실행). 출발 자세로 천천히 가고, 도착을 확인한 뒤 왕복이나 재생을 한다 |
| `README.md` | 이 문서 |

## 1. 순서

사람 없이 진행한다. 단계마다 사용자가 대화에서 "시작"이라고 답한 뒤 진행하고, 스크립트에서도 "시작"을 한 번 더 입력한다.
한 단계가 끝나면 결과를 보고, 다음으로 갈지 사용자가 정한다.

| 차례 | 단계 | 생성기 | 하는 일 | 최대 시간 | 명령 |
|---|---|---|---|---|---|
| 1 | ⓪ 홈 | 공식 예제 | 공식 `move_to_start_example_controller`로 홈에 둔다(예제 코드·설정 그대로, 11-19 2b와 같은 방식) | 15 s | `--execute 0` |
| 2 | ① 제자리 유지 | current | 브리지를 켜고 목표를 보내지 않는다. 브리지는 켤 때 자세를 명령한다(holding) | 30 s | `--execute 1 --generator current` |
| 3 | ① 제자리 유지 | ruckig | 같음 | 30 s | `--execute 1 --generator ruckig` |
| 4 | ② 느린 왕복 | current | 도착 확인 → 공식 예제 크기 왕복 2번 → 끝 자세 2 s | 70 s | `--execute 2 --generator current` |
| 5 | ② 느린 왕복 | ruckig | 같음 | 70 s | `--execute 2 --generator ruckig` |
| 6 | ③ 저속 기록 재생 | **ruckig** (4구간) | 홈 → 기록 첫 자세로 천천히 → 도착 확인 → `m1b_AB_uni_s0` 재생(5.35 s) → 끝 자세 2 s → 처음 자세로 천천히 돌아옴 | 100 s | `--execute 3` |
| 7 | ④ 움직이는 중 끊김 | ruckig (4구간) | ③과 같은 설정·기록을 재생하다 CSV 줄 69(B) 또는 31(A) 뒤 보내기를 멈춘다. 다시 보내지 않음. 실행 한 번에 한 곳. **순서 B → A (느린 곳 먼저)**: ⓪ 홈 → ④ B → 분석 → ⓪ 홈 → ④ A → 분석. 불합격이면 다음 끊김으로 가지 않는다. 준비·근거: `STEP4_PREP.md` (2026-11-19) | 60 s | `--execute 4 --cut B` 다음 `--cut A` |

- ③의 생성기는 **ruckig**(4구간 조준, `controller_dev/ruckig/REPORT.md`)로 정했다(2026-11-19). 스크립트의 `STEP3_GENERATOR="ruckig"`. current는 대안으로 남긴다. 비어 있으면 스크립트가 ③을 거부한다.
- ②는 한 바퀴를 다 돌아 출발 자세(홈)에서 끝난다. 그래서 ③은 홈에서 시작한다.

**브리지 단계(①②③) 안의 순서** (`run_real_step3.sh`):
1. 자동 점검: realtime 커널, 컨테이너 실행 중, 컨테이너 안에 남은 ros2 프로세스 없음, 로봇 ping 응답, 결과 폴더가 아직 없음.
2. 터미널에 "시작" 입력.
3. 결과 폴더에 브리지 설정 **복사본**을 만들고 몇 줄만 덮어쓴다(6절 값). 원본 설정과 브리지 코드는 고치지 않는다.
4. ros2 bag 기록 시작.
5. `franka.launch.py`로 실제 로봇에 접속한다(`namespace:=NS_1`, `controllers_yaml:=` 복사본).
6. **브리지는 단계 시작 전에 spawner로 한 번만 켠다.** 실행 중에 `switch_controllers`로 껐다 켜지 않는다. spawner가 실패하면 목표를 보내지 않고 끝낸다.
7. (②③만) `target_source.py`가 목표를 보낸다.
8. **단계가 끝나면 목표를 멈춘다.** 브리지의 끊김 처리(`target_timeout` 0.1 s)가 가속도·저크 한계 안에서 감속해 그 자리에 세운다.
9. 3 s 뒤 launch에 INT를 보낸다. 이때 controller_manager가 브리지를 끈다. 위치 방식은 끌 때 명령을 바꾸지 않는다.
10. bag 종료, 남은 프로세스 확인. launch.log에서 reflex·libfranka 오류를 찾아 run.log에 남긴다.

결과 위치: `~/franka_ws/franka_ros2/_real_results/<날짜>_step3/<단계>_<이름>_<생성기>/`.
컨테이너는 이 폴더만 볼 수 있으므로, `target_source.py`와 기록 CSV도 실행할 때 여기로 복사한다.

## 2. 실행 중 규칙

- 실행 중에는 **ros2 bag 기록만** 한다. `ros2 param get`, `ros2 topic hz`, `ros2 topic echo`, `ros2 control list_controllers`, `switch_controllers`를 쓰지 않는다.
  - **예외 (2026-11-19 밤 사용자 결정):** 끝내는 정지 단계에서만 `ros2 control switch_controllers --deactivate <명령 컨트롤러>`와 `list_controllers`를 쓴다. 명령 컨트롤러를 먼저 끄고(제어 모드 정상 종료), 확인한 뒤 launch INT를 보낸다. ④ B에서 INT 뒤 정지 과정에 reflex가 났기 때문이다. 근거와 가짜 하드웨어 점검은 `SHUTDOWN_DOMAIN41.md`에 있다.
  - **도메인 41 (2026-11-19 밤):** 모든 ros2 명령은 `ROS_DOMAIN_ID=41 ROS_LOCALHOST_ONLY=1`로 돈다(`c6/T2_PREP.md` 5.1 방식 A).
  11-19 첫 실물 실행에서 로봇이 `communication_constraints_violation`으로 멈췄다. 실행 중 `param get`과 `topic hz` 3개가 실시간 루프와 겹친 것이 원인이었다(`controller_dev/real_examples_20261119.md` 2번, 2b번).
- 기존 MPC 재생 스크립트(`fr3_mpc_bridge/scripts/run_mpc_replay.py`)는 실물에 쓰지 않는다. 기록마다 `switch_controllers`로 껐다 켜고, 출발 자세 목표를 한 번에 보내기 때문이다.
- 호스트에서는 `ps`로 스레드 목록을 **시작(컨트롤러 켠 뒤)과 끝(목표를 멈춘 뒤)에 한 번씩만** 남긴다(`ps_snapshots.txt`). 2026-11-19 실물 ①에서 1 s마다 남기던 것을 줄였다.
- 목표 발행기는 `/NS_1/franka/joint_states`를 구독해 지금 자세와 도착을 확인한다. 명령줄 도구가 아니라 자기 노드의 구독이다.
- 설정 줄 `trajectory_generator: current|ruckig`, `ruckig_max_acceleration`, `ruckig_max_jerk`, `ruckig_lookahead`, `bad_state_stop_cycles`는 실제 코드(`fr3_mpc_bridge/src/mpc_target_controller.cpp` `on_init`)의 이름과 같다(2026-11-19 확인). 스크립트의 덮어쓰기를 설정 복사본에 그대로 적용해 읽어 보면 `mpc_target_controller` 아래에 `use_robot_time: true`, `ruckig_max_acceleration: 4.0`, `ruckig_max_jerk: 4000.0`이 들어간다.

## 3. 기록할 토픽과 지표

**bag 토픽** (네임스페이스 `/NS_1`)

| 토픽 | 주기 | 왜 |
|---|---|---|
| `/NS_1/franka_robot_state_broadcaster/robot_state` | 1 kHz | **지표의 기준.** 명령 각도 `desired_joint_state`(libfranka `q_d`, `dq_d`), `ddq_d`, 측정 각도 `measured_joint_state`, 로봇 시간 `time`, robot_mode, current_errors, last_motion_errors, `control_command_success_rate` |
| `/NS_1/mpc_target_controller/target` | 60 Hz | 실제로 보낸 목표 |
| `/NS_1/mpc_target_controller/debug` | **100 Hz** (`debug_publish_every_n: 10`) | 보조: 멈춤 여부 [44], 보호 장치 횟수 [36-43], 컨트롤러 자체 한계 감시 [76-81], dt [68] |

- 2026-11-19 밤: 실행 중 부하를 줄이려고 위 세 토픽만 기록한다. `/NS_1/franka/joint_states`(1 kHz), `/NS_1/joint_states`(30 Hz), `/rosout`은 뺐다. 경고·오류 문장은 launch.log에 남는다. ⓪은 robot_state만 기록한다.
- `joint_state_publisher`(실물 ①에서 평균 CPU 38%)는 `franka.launch.py`에 끄는 인자가 없다(조건 없이 실행. 인자는 출력 주기 `joint_state_rate`뿐). 패키지 파일은 고치지 않으므로 그대로 둔다.

- 한계 위반 검산과 따라가기 지연은 **Franka robot_state(1 kHz)의 명령 각도와 실제 각도**로 계산한다.
- debug는 10주기마다라서 1 ms 명령을 다시 차분하는 데는 쓰지 않는다.
- `q_d`는 로봇이 보고하는 "Desired joint position"이다(`libfranka/include/franka/robot_state.h:235-239`).

**위치 명령 경로의 필터·rate limiter (설치된 소스: franka_ros2 3b50164, libfranka 0.20.4 95b406f4, 로컬 변경 없음)**

| 단계 | 위치 | 값 |
|---|---|---|
| franka_hardware가 제어 시작 | `franka_hardware/src/robot.cpp:321-330` `startJointPositionControl(kJointImpedance)` | `limit_rate`, `cutoff_frequency` 인자 자체가 없다 |
| libfranka 시작 | `libfranka/src/robot.cpp:263-276` `Robot::startControl` → `ActiveMotionGenerator` | 필터 없음 |
| libfranka 1 ms 쓰기 | `libfranka/src/active_motion_generator.cpp:22-62` → `robot_impl.cpp:132-136`, `:388-396` | 받은 값을 `q_c`에 그대로 넣어 보낸다 |
| franka_hardware 1 ms 쓰기 | `franka_hardware/src/robot.cpp:187-208` `writeOnceJointPositions` | 저역 통과 필터와 rate limiter가 있지만 둘 다 꺼져 있다 |
| 위 두 스위치 | `franka_hardware/include/franka_hardware/robot.hpp:341-344` | `joint_position_command_rate_limit_active_{false}`, `joint_position_command_low_pass_filter_active_{false}`, `low_pass_filter_cut_off_freq{100.0}`. 이 값을 바꾸는 코드는 없다(grep: 읽는 곳 robot.cpp:194, 198, 201뿐) |

- `limit_rate`(기본 false), `cutoff_frequency`(기본 `kDefaultCutoffFrequency` = 100 Hz, `lowpass_filter.h:21`)는 `Robot::control()` 콜백 방식에만 있다(`libfranka/src/robot.cpp:53-115`). franka_hardware는 이 방식을 쓰지 않는다.
- **결론: 저역 통과 필터는 꺼져 있다.** 차단 주파수 100 Hz는 정의만 되어 있고 쓰이지 않는다. 그래서 브리지 출력이 그대로 `q_c`로 간다.
  - `q_d`와 따라가기 지연에 필터 몫은 없다. 명령 → 실제 지연(11-19 공식 예제 6 ms)은 로봇 안 관절 임피던스 제어기의 응답이다.
  - 참고로, 켜져 있었다면 1 ms 1차 필터(이득 = dt / (dt + 1/(2π·100)) ≈ 0.386, `lowpass_filter.cpp:27-28`)가 들어간다. 이 필터는 느린 신호를 시간 상수 1/(2π·100) ≈ 1.6 ms만큼 늦춘다.
- 남은 확인: `q_d`가 같은 주기의 `q_c`와 같은지, 한 주기 늦은 값인지는 소스로 알 수 없다(로봇 안 동작). 첫 실행 뒤 debug [69-75](100 Hz 표본)와 `q_d`를 비교해 0 ms인지 1 ms인지 적는다.

**분석 스크립트 `analyze_step3.py`** (호스트에서 ROS 없이 실행)
- 실행: `python3 -I analyze_step3.py <결과 폴더>/bag [--json <파일>]`
- bag의 sqlite를 읽기 전용(immutable)으로 열고, 작은 CDR 해석기로 robot_state, target, debug를 푼다. 형식은 `franka_msgs/msg/*.msg`에서 읽는다.
- 같은 폴더의 `launch.log`, `target_log.json`이 있으면 함께 본다.
- 출력: 아래 표의 지표와 통과 판정(화면, `--json`).
- 지연 방법은 `controller_dev/scripts/lag_real.py`와 같다(0\~400 ms, 1 ms 간격 RMS 최소, 로봇 시간축, 움직이기 시작 3 s 뒤 \~ 끝 0.5 s 전). 여기에 관절별 2 s 창의 중앙값과 최대를 더했다.
- 검증 (11-19 기록, 읽기만 함. 실행 전후 bag md5가 같음):

| 기록 | 결과 | 11-19 보고 |
|---|---|---|
| 3 joint_position | 명령 → 실제 7개 합침 **6 ms**, 관절별 전체 창 **5, 7, 6, 6, 7, 6, 6 ms**<br>2 s 창 중앙값 5 / 8 / 7 / 6.5 / 8 / 6 / 6, 최대 7 / 11 / 9 / 9 / 11 / 9 / 10 ms<br>위반 0/0/0 (최대 비율 0.012 / 0.197 / 0.405), 시간 건너뜀 최대 4.0 ms, 오류 없음 → **통과** | 6 ms, 관절별 5, 7, 6, 6, 7, 6, 6 ms (같음) |
| 2 move_to_start (reflex로 멈춘 실행) | 시간 건너뜀 최대 26 ms, launch.log reflex 2줄 → **불통과** | reflex `communication_constraints_violation`, 26 ms 건너뜀 (같음) |

- 2번에서 robot_state의 오류 필드는 비어 있었다. 멈춘 뒤의 줄은 같은 로봇 시간이 반복돼 빠지기 때문이다. 그래서 오류 판정은 launch.log도 같이 봐야 한다.

**지표** (모두 끝난 뒤 bag에서 계산한다. `analyze_step3.py`)

| 지표 | 계산 (robot_state 기준) | ⓪ | ① | ② | ③ |
|---|---|---|---|---|---|
| 한계 위반 | `q_d`를 **로봇 시간 `time`** 축으로 후방 차분해 속도·가속도·저크를 구한다. 사양(자세별 속도, 10 rad/s², 5000 rad/s³)과 비교해 위반 주기 수와 최대 비율을 낸다. `dq_d`, `ddq_d`의 최대 비율도 같이 적는다. 보조로 debug [76-78] 마지막 값을 본다 | 참고 | ● | ● | ● |
| 따라가기 지연 | (a) 목표 → 명령: target(60 Hz, bag 받은 시각) 대 `q_d` (b) 명령 → 실제: `q_d` 대 `measured_joint_state.position`(같은 메시지라 시간축이 같다). 관절마다 0\~400 ms, 1 ms 간격으로 지연을 바꿔 RMS가 최소인 값을 찾는다(11-19 `lag_real.py`와 같은 방법). 창은 움직이는 구간만. **관절별 중앙값과 최대**를 적는다 | - | - | ● | ● |
| 정적 오차·떨림 | `q_d − 측정`의 평균·최대, 측정 속도 RMS. 11-19 정지 구간 0.71 mrad/s와 비교 | - | ● | 끝 유지 | 끝 유지 |
| Franka 오류 | current_errors·last_motion_errors가 비어 있는지, robot_mode가 MOVE로 이어지는지(REFLEX = 4 없음), launch.log의 `reflex`·`libfranka` 문장 | ● | ● | ● | ● |
| 통신 | 로봇 시간 건너뜀(1 ms 넘는 간격)의 횟수와 최대, `control_command_success_rate` 최소·평균 | ● | ● | ● | ● |
| 멈춤 시간 | 마지막 목표 → 멈춤 상태(debug [44] = 1, 100 Hz) → `dq_d`가 0이 된 시각 → 측정 속도가 잡음 수준이 된 시각 | - | - | 끝에서 | 끝에서 |
| 도착 확인 | target_log.json의 arrived, 걸린 시간, 마지막 최대 오차 | - | - | ● | ● |
| 보호 장치 | debug [36-43]: 받은 목표 수, 한계 자르기 0, timeout(끝의 1번만), bad_state 0 | - | ● | ● | ● |

**단계 통과 기준** (모두 만족해야 다음 단계로 간다. 2026-11-19 밤 바꿈)
- 한계 위반 0 (속도·가속도·저크, robot_state `q_d` 재차분 기준)
- Franka 오류 0 (current_errors, last_motion_errors, reflex 없음)
- 통신 성공률(`control_command_success_rate`, MOVE 줄) 최소 0.9 이상. **판정에서는 계산에 쓴 줄(MOVE, 성공률 > 0)의 처음 100 ms(100주기)를 뺀다**(2026-11-19 22:3x 사용자 결정, `analyze_step3.py`의 `PASS_SR_WARMUP_S`).
  성공률은 최근 100주기 평균이라 제어 시작 직후에는 채워지는 동안 낮게 나온다. step3b ⓪에서 0.727로 시작해 85 ms 동안 꾸준히 올라 1.0이 됐고, 그동안 로봇 시간 건너뜀은 0번이었다(명령을 놓친 것이 아님).
  출력의 '성공률 최소'는 계산 값 그대로 남기고, '판정용 성공률 최소'를 따로 적는다. 바꾸기 전 사본: `backup_20261119_before_srwarmup/`.
- 로봇 시간 건너뜀은 기록하고, 최대가 5 ms를 넘으면 **경고**로 표시한다(불통과 아님). 이전 기준(5 ms 이하 통과)으로는 11-19 중력 보상·관절 임피던스 예제와 오늘 ①이 불통과였다(아래 8절 표).
- **Ruckig 오류는 판정에 쓰지 않는다**(2026-11-20 사용자 결정, 사본 `backup_20261120_before_ruckigwarn/`). `analyze_step3.py`가 launch.log의 `ruckig: updates=… errors=… last_error=…` 줄을 읽어 기록하고, 위반이 0이면 횟수와 last_error를 **경고**로 적는다.
  근거: T3(`controller_dev/c6/T3_REPORT.md`)에서 −111이 1분에 4번 났다. 모두 한 관절이 속도 한계 가까이에서 감속하던 평소 추종 중이었고, 대체 동작(1주기 감속)은 한계 안이었으며 위반은 0이었다.
- 따라가기 지연은 관절별 중앙값과 최대를 기록한다. 이번에는 통과 기준이 아니라 기록 항목이다. 참고: 공식 관절 위치 예제는 명령 → 실제 5\~7 ms였고, 가짜 하드웨어에서 목표 → 명령은 15\~16 ms였다.

## 4. 현장 점검표

**실행 전 (사람이 확인, 매 단계)**
- [ ] 비상정지 담당: **사용자가 직접 누른다.** 로봇 옆의 비상정지 버튼을 쓰고, 실행 중에는 버튼에 손을 올려 둔다. "사람 없이"는 로봇 작업 공간에 사람이 없다는 뜻이다.
- [ ] 비상정지 버튼 위치: 로봇 옆. 버튼이 손이 닿는 곳에 있고, 눌렀을 때 동작하는지 확인했다.
- [ ] 영상 기록: **이번 실행에서는 하지 않는다.**
- [ ] 로봇 주변 반경(팔이 닿는 거리 + 여유) 안에 사람과 물건이 없다. 케이블이 팔 동작 범위에 걸리지 않는다.
- [ ] Desk에서 오류가 없다(빨간 표시 없음). reflex가 남아 있으면 Desk에서 사람이 풀고 원인을 기록한다.
- [ ] **Desk의 충돌 감지 기준과 안전 설정(속도 제한 등)은 바꾸지 않는다. 실행 전 지금 값을 기록한다**: ____________ (사진 파일 또는 값)
  - franka_hardware는 시작할 때 충돌 기준을 설정하지 않는다. 서비스로 요청할 때만 바꾼다(`franka_hardware/src/robot.cpp:401-460`). 그래서 마지막으로 설정된 값이 그대로 쓰인다.
  - 메뉴 이름은 현장 Desk 버전을 보고 적는다.
- [ ] 브레이크가 풀려 있고 FCI가 켜져 있다(Desk).
- [ ] (③ 전) 로봇이 홈 근처에 있다. 기록 첫 자세까지 가장 큰 차이는 J2 약 1.14 rad이고, 다가가기에 약 13 s 걸린다.

**실행 중**
- 이상한 소리, 떨림, 예상과 다른 방향의 움직임이 보이면 바로 비상정지를 누른다. 스크립트 중단(Ctrl-C)보다 먼저 한다.

**오류가 났을 때 복구 순서**
1. 로봇이 섰는지 본다. 움직이면 비상정지.
2. 스크립트가 launch를 끝내게 둔다(또는 Ctrl-C). 남은 프로세스가 없는지 확인한다(`run.log` 끝 줄).
3. launch.log와 `/rosout`에서 오류 문장을 그대로 기록한다.
   - 실행 중 libfranka 예외가 나면 franka_hardware의 `read()`가 `stopRobot()`을 부르고 ERROR를 돌려준다(`franka_hardware/src/franka_hardware_interface.cpp:241-245`).
4. Desk에서 오류 상태를 확인하고 사람이 푼다.
   - **주의(자동 복구):** franka_hardware는 위치 제어를 시작하다 실패하면 `automaticErrorRecovery()`를 스스로 부르고 다시 시작한다(`franka_hardware/src/robot.cpp:321-330`, 다른 방식도 298-352).
   - 그래서 오류를 풀지 않고 다시 실행해도 거부되지 않고 움직일 수 있다. **원인을 기록하고 사람이 Desk에서 확인한 뒤에만** 다시 실행한다.
   - 실행 중이면 `~/error_recovery` 액션(`franka_action_server.cpp:21-25`)으로도 풀 수 있다. 하지만 실행 중 ros2 명령을 쓰지 않는다는 규칙에 걸리므로 이번 절차에서는 쓰지 않는다.
5. 다시 할 때는 ⓪ 홈부터 한다. 결과 폴더는 덮어쓰지 않으므로, 이전 폴더 이름을 바꾸거나 날짜를 바꾼다.

## 5. 단계별 목표

### 5.1 ② 느린 왕복 (결정: 7관절 모두, 4.5°, 주기 10 s)
- 공식 `joint_position_example_controller`와 같은 모양과 크기다(`franka_example_controllers/src/fr3/joint_position_example_controller.cpp:75`).
  `q = q0 − (π/16 · 0.2) · (1 − cos(π t / 5))`
- 진폭 0.0785 rad(4.5°), 주기 10 s, 최대 속도 0.0247 rad/s, 최대 가속도 0.0155 rad/s². 7관절 모두 같은 방향이다.
- 11-19에 같은 크기로 공식 예제를 돌렸을 때 오류가 없었고, 명령 → 실제 지연은 6 ms였다(`real_examples_20261119.md` 3번).
- 2번 왕복(20 s)한다. 앞에 지금 자세 1 s와 도착 확인(최대 15 s)을 두고, 뒤에 끝 자세 2 s를 둔다. 계획상 최악 38 s다.
- 공식 예제는 1 kHz로 직접 명령한다. 여기서는 60 Hz 목표로 보내고 브리지가 잇는다. 그래서 이 단계가 브리지의 잇기와 생성기를 실물에서 처음 확인하는 단계다.

### 5.2 ③ 저속 기록 재생 (결정: `slowc_acc10_m1b_AB_uni_s0`만, 재생 뒤 돌아옴)
- 다가가기: 지금 자세(홈)에서 기록 첫 자세까지 1-cos 모양으로 잇는다. 관절별 최대 0.15 rad/s다.
- 도착 확인 (결정): 모든 관절 오차 0.01 rad 이내가 0.5 s 이어지면 도착이다. 15 s 안에 도착하지 않으면 재생하지 않고 보내기를 멈춘다(브리지가 그 자리에 선다).
- 재생 5.35 s → 끝 자세 2 s → 처음 자세로 0.15 rad/s 이하로 돌아옴 → 2 s 유지 → 보내기 멈춤.
- 보내기 전에 모든 목표를 검사한다. 관절 한계에서 0.15 rad 안쪽인지, 다가가기·돌아오기 ≤ 0.15 rad/s인지, 재생 ≤ 0.30 rad/s인지 본다. 하나라도 걸리면 아무것도 보내지 않는다.
- 홈에서 출발한다고 두고 계산하면: 다가가기 12.9 s, 최악 47.4 s(도착 대기 15 s 포함). 재생 최대 속도는 0.091 / 0.105 / 0.038 / 0.189 / 0.055 / 0.080 / 0.094 rad/s다.

### 5.3 ④ 움직이는 중 끊김 (2026-11-19 준비, 실행 전)
> 끊는 곳 B(CSV 줄 69, 느린 곳)를 먼저, 그다음 A(31). 끊은 뒤 다시 보내지 않음. 지표: 기존 판정 + 마지막 목표 → 멈춤 시간, 더 간 거리(관절별, 손끝).
> ④ 판정(2026-11-19 사용자 결정): 기존 판정 + 더 간 거리(명령, 관절 최대) ≤ 예상의 1.5배 + 마지막 목표부터 멈춤까지 ≤ 0.3 s. 불합격이면 다음 끊김 단계로 가지 않는다(`analyze_step4.py`).
> 분석 `analyze_step4.py`, 오프라인 근거 `step4_offline.py`, 자세한 내용과 실행 순서는 `STEP4_PREP.md`.

## 6. 브리지 한계 (결정)

| 파라미터 | 첫 실물 값 | 기본값 | 근거 |
|---|---|---|---|
| `position_velocity_scale` | **0.12** | 0.9 | 아래 표 |
| `position_max_acceleration` | **4.0** rad/s² | 8 | ③ 기록의 60 Hz 차분 가속도 최대 3.31(J6, part 기록 포함) × 1.2 = 3.97 |
| `position_max_jerk` | **4000** rad/s³ | 4000 | 기본 그대로 |
| `debug_publish_every_n` | **10** | 1 | 지표는 robot_state로 계산 |
| `trajectory_generator` | **ruckig** (③), ①②는 current와 ruckig 각각 | current | 7절 2 |
| `ruckig_max_acceleration`, `ruckig_max_jerk` | **4.0, 4000** | 9.8, 4000 | 같은 한계를 맞춤. 속도는 `position_velocity_scale`(0.12)을 두 생성기가 같이 쓴다 |
| `ruckig_lookahead` | 4 | 4 | 기본값이지만 스크립트에 적어 둔다 |
| `bad_state_stop_cycles` | 10 | 10 | 상태 NaN이 이어지면 감속 정지(8절 1). 기본값이지만 적어 둔다 |
| `use_robot_time` | **true** | true | 실물은 로봇 시계(robot_time)로 진행. false는 가짜 하드웨어 리허설에만 쓴다 |
| `initial_command_from_q_d` | true | true | 켠 뒤 첫 명령을 로봇의 q_d에서 시작(8절). `use_robot_time: true`일 때만 쓰인다 |

**왜 낮추나:** 브리지 위치 방식은 목표가 멀면 자세별 속도 한계 × `position_velocity_scale`까지 가속한다. 기본 0.9이면 J1-4는 약 2.36 rad/s다. 목표 발행기가 천천히 보내더라도, 목표가 잘못 튀면 그 속도로 갈 수 있다.

**속도 비율 0.12의 근거:** 저속 기록 두 개의 관절별 최대 속도(q_cmd를 60 Hz로 차분)에서 계산했다(`controller_dev/jtc/mpc_traj_export/real_prep1/export_mpc_cmd/slowc_acc10/`).

| | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
|---|---|---|---|---|---|---|---|
| `m1b_AB_part_s0` | 0.066 | 0.244 | 0.084 | 0.234 | 0.097 | 0.117 | 0.116 |
| `m1b_AB_uni_s0` (재생할 기록) | 0.091 | 0.105 | 0.038 | 0.189 | 0.055 | 0.080 | 0.094 |
| 두 기록 최대 × 1.2 (rad/s) | 0.109 | 0.293 | 0.101 | 0.281 | 0.116 | 0.141 | 0.140 |
| 사양 속도 한계 | 2.62 | 2.62 | 2.62 | 2.62 | 5.26 | 4.18 | 5.26 |
| 비율 | 0.042 | 0.112 | 0.038 | 0.107 | 0.022 | 0.034 | 0.027 |

- 브리지에는 관절별 속도 한계가 없고 비율 하나만 있다. 그래서 모든 관절을 담는 가장 작은 비율 0.112를 올려 0.12로 정했다.
- 0.12이면 J1-4는 0.31 rad/s, J5·J7은 0.63 rad/s, J6은 0.50 rad/s가 상한이다. 다가가기 0.15 rad/s와 왕복 0.025 rad/s도 이 안이다.
- 관절 한계 가까이에서는 자세별 한계가 사양보다 작다. 그러면 더 느려질 뿐이다.
- 이 값들은 실행할 때 결과 폴더의 설정 **복사본**에만 들어간다. 브리지 코드와 설정 파일은 고치지 않는다.

## 7. 정한 것 (2026-11-19)

1. 브리지 한계: 속도 비율 0.12, 가속도 4.0, 저크 4000.
2. 생성기: ①②는 current와 ruckig를 각각 한 번씩 한다. ③은 **ruckig**(4구간)로 한다(2026-11-19 결정, `STEP3_GENERATOR="ruckig"`).
3. 재생 기록: `m1b_AB_uni_s0`만.
4. ① 전에 공식 move_to_start로 홈에 둔다(⓪). 기록 첫 자세로 가는 방법은 5.2절대로 한다.
5. 재생 뒤 처음 자세로 돌아온다.
6. 도착 기준: 0.01 rad, 0.5 s 유지, 최대 15 s.
7. 왕복: 7관절 모두, 4.5°, 주기 10 s.
8. debug는 10주기마다. 한계 위반 검산과 지연은 robot_state의 명령 각도와 실제 각도로 한다.
9. 움직이는 중 끊김은 ④로, ③ 통과 뒤 다음 실물 실행에서 한다.
10. Desk 충돌 감지 기준은 바꾸지 않는다. 실행 전 지금 값을 기록한다.
11. 비상정지는 로봇 옆의 비상정지 버튼을 쓰고, 사용자가 직접 누른다. 영상은 이번 실행에서 기록하지 않는다.
12. 통과 기준: 위반 0, Franka 오류 0, 로봇 시간 건너뜀 최대 5 ms 이하. 지연(관절별 중앙값, 최대)을 지표에 더한다. **(2026-11-19 밤 바꿈: 위반 0, Franka 오류 0, 통신 성공률 최소 0.9 이상. 건너뜀 5 ms 초과는 경고. 3절)**

**아직 남은 것:** q_d와 브리지 출력의 시간 차(0 또는 1 ms) 확인(첫 실행 뒤), 8절 "남은 일". (③ 생성기 선택, Ruckig 파라미터 이름 확인, NaN 수정은 끝냄.)

## 8. 실물 전에 고칠 것

> 갱신 2026-11-19 밤. 1번은 고쳤다. 남은 일은 맨 아래 "남은 일"에 적는다.

**고친 것**

1. **상태 NaN 처리 (고침).** 위치 방식에서는 상태 값이 NaN이어도 생성기(current 추종기, Ruckig)가 자기 상태로 다음 명령을 이어서 낸다. NaN이 `bad_state_stop_cycles`(기본 10) 주기 이어지면 끊김과 같이 멈춤 상태로 바꿔 한계 안에서 감속해 세운다. 토크 방식은 예전 그대로다.
   - 위치: `fr3_mpc_bridge/src/mpc_target_controller.cpp:94-115` (`update()`), 파라미터 `:403`.
   - 확인: 컨트롤러 라이브러리를 그대로 불러 상태 값에 NaN을 넣는 시험(`controller_dev/ruckig/nan_test/`).
     - 짧은 NaN(3주기): 한 주기 속도 변화가 평소 최대 이하다. 고치기 전에는 0.33\~0.35 rad/s 꺾였고, 가속도가 1,063\~1,066 rad/s²까지 나왔다.
     - 긴 NaN(300주기): 10주기 뒤 감속해 섰다. 1.06 rad/s에서 current는 170 ms, ruckig은 115 ms 걸렸고, 위반은 0이다. 고치기 전에는 그 자리에서 바로 섰다.

**가짜 하드웨어 리허설 (③, 2026-11-19 21:24)**

- 스크립트: `run_fake/run_fake_step3.sh`. 이 폴더의 실물 스크립트는 고치지 않았고 부르지도 않았다. 같은 순서를 가짜 하드웨어로 따로 돌렸다.
- 실물과 다른 점: `use_fake_hardware:=true`, `use_robot_time: false`(가짜 하드웨어에는 robot_time이 없다), `debug_publish_every_n: 1`(robot_state가 없어 debug로 분석한다).
- 분석: `analyze_step3.py`의 사본 `real_step3_fake/analyze_step3_fake.py`(robot_state가 없을 때만 debug로 계산). 원본 `analyze_step3.py`는 바꾸지 않았다. 사본은 11-19 관절 위치 예제 기록에서 원본과 출력이 같았다(지연 6 ms, 관절별 5/7/6/6/7/6/6 ms).
- 결과 (`franka_ros2/_real_results_fake/20261119_212439_fake_step3_ruckig/analysis.json`):
  - 위반 0/0/0, 최대 비율 0.072/0.400/0.734.
  - 목표 → 명령 지연 15 ms (관절별 2 s 창 최대 17 ms).
  - Ruckig 오류 0, 계산 평균 17 µs, 최대 44 µs.
  - 다가가기 12.5 s 뒤 도착 확인(0.5 s) → 재생 → 끝 자세 2 s → 처음 자세로 돌아옴(차이 1e-12 rad) → 멈춤 상태.
- 참고: 다가가기에서 J2 명령 속도 최대가 0.154 rad/s였다. 목표 발행기의 계획 상한 0.15보다 3% 높다(Ruckig이 60 Hz 목표 사이를 잇는 몫). 브리지 상한 0.31 rad/s 안이다.

**2026-11-19 실물 ① 결과와 그 뒤에 고친 것**

- ⓪ 통과. ① current를 두 번 했다(`1_hold_current_try1`: governor schedutil, `1_hold_current`: performance). 위반 0, Franka 오류 0이었지만 로봇 시간 건너뜀이 6.0, 7.0 ms라서 그때 기준으로 불통과였고, 실물은 거기서 멈췄다.
  - 건너뜀은 bag에서 빠진 것이 아니라 PC 제어 루프가 명령을 실제로 놓친 것이다. 건너뜀마다 통신 성공률이 같은 크기로 떨어졌다(7 ms → 0.93).
  - 제어 스레드는 SCHED_FIFO 98이었고, 커널은 PREEMPT_RT다. 원인은 찾지 못했다.
- **켜는 순간의 명령 계단 (고침).**
  - 무엇이 문제였나: 두 실행 모두 MOVE 첫 주기에 q_d가 2\~5 µrad 뛰었다. 저크 비율이 최대 0.918이었다. 브리지의 첫 명령은 측정 각도였는데, 로봇의 q_d와 측정 잡음만큼 달랐기 때문이다.
  - 명령 인터페이스 초기값으로는 고칠 수 없다. franka_hardware가 초기값을 `robot_state.q`(측정)로 채우기 때문이다(`franka_hardware_interface.cpp:209-210`).
  - 그래서 위치 방식 + `use_robot_time: true`일 때 `<로봇>/robot_state` 상태 인터페이스(franka::RobotState 주소)도 읽는다. 켠 뒤 첫 update에서 두 생성기를 그 주기의 `q_d`로 다시 시작한다(libfranka 예제와 같은 방식). 읽을 수 없거나 NaN이면 측정 각도를 그대로 쓰고 끌 때 로그에 `fallbacks`로 센다. 가짜 하드웨어와 Gazebo는 robot_state가 없어 측정 각도로 시작한다(그곳에서는 측정 = 명령).
  - 코드: `fr3_mpc_bridge/src/mpc_target_controller.cpp` `initFromRobotQd()`, 파라미터 `initial_command_from_q_d`(기본 true).
  - 확인: `controller_dev/ruckig/qd_init_test/`. 컨트롤러 라이브러리를 직접 불러 q_d를 측정 각도와 최대 4.6 µrad 다르게 넣었다. 고치기 전에는 첫 3주기 저크 9,200 rad/s³(비율 1.84)였고, 고친 뒤에는 0이다(첫 명령 = q_d). 두 생성기 모두 같다. 리허설(가짜 하드웨어)은 이전과 같았다: 위반 0, 지연 15 ms, Ruckig 오류 0.
- **실행 중 부하 줄이기:** bag 토픽 3개만 남김, ps는 시작과 끝 한 번씩(2절, 3절). `joint_state_publisher`는 끌 인자가 없어 그대로 둔다.
- **판정 기준 바꿈 (3절).** `analyze_step3.py`는 판정 부분만 바꿨다(사본: `backup_20261119_before_loadcut/`). 다시 판정한 결과는 아래와 같다. 기록 파일은 바뀌지 않았다(md5 같음).

| 기록 | 이전 판정 | 새 판정 | 건너뜀 최대 | 성공률 최소 |
|---|---|---|---|---|
| 11-19 1 중력 보상 | 불통과 | 통과, 경고 | 7.0 ms | 0.92 |
| 11-19 2 move_to_start (reflex) | 불통과 | 불통과 (Franka 오류) | 26.0 ms | 0.99 |
| 11-19 2b / 3 / 4 | 통과 / 통과 / 불통과 | 통과 / 통과 / 통과, 경고 | 1.0 / 4.0 / 5.0 ms | 0.94 / 0.97 / 0.92 |
| 오늘 ⓪ / ① try1 / ① | 통과 / 불통과 / 불통과 | 통과 / 통과, 경고 / 통과, 경고 | 1.0 / 6.0 / 7.0 ms | 0.97 / 0.95 / 0.93 |

**내일 시작 전 할 일**

1. CPU governor를 performance로 바꾼다(사용자가 직접, 예: `sudo cpupower frequency-set -g performance`). **재부팅하면 schedutil로 돌아간다.** 바꾼 뒤 `cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor`로 16개 모두 performance인지 확인한다.
2. 원격 접속(anydesk 등)을 가능하면 끈다. 화면을 보는 창(chrome 등)도 줄인다.
3. 브리지를 다시 빌드한 상태인지 확인한다(첫 명령 q_d, NaN 수정이 들어간 빌드). ⓪부터 다시 한다. ① current는 새 결과 폴더로 한다(오늘 폴더는 덮어쓰지 않는다).

**남은 일 (실물 ③ 전)**

- ①②를 실물에서 먼저 한다(current, ruckig 각각). 특히 **Ruckig은 robot_time 시간 기준(`use_robot_time: true`)으로 돌려 본 적이 없다.** 가짜 하드웨어와 Gazebo는 고정 주기만 쓸 수 있다.
  - 로봇 시간으로 진행하면 주기를 놓쳤을 때 dt가 2 ms가 되고, Ruckig은 그 dt만큼 진행한다(`delta_time = dt`).
  - ①② 결과에서 Ruckig 오류 수(끌 때 로그의 `ruckig: ... errors=`)와 한계 위반을 본다.
- 첫 실행 뒤 q_d와 브리지 출력의 시간 차(0 또는 1 ms)를 확인한다(3절).
- Ruckig은 목표가 빠지거나 끊겼다 다시 올 때 드물게 계산에 실패한다(오프라인 600회 중 19번, 코드 -111/-110).
  - 그때는 1주기 감속하고 다음 주기에 돌아온다. 위반은 없었다.
  - ③은 목표를 빠짐없이 보내므로 해당이 적지만, 끌 때 로그의 `last_error`와 실패한 입력을 확인한다.

**이전 기록 (고치기 전 설명)**

1. **상태 값이 NaN인 주기에 같은 위치 명령이 다시 나간다.**
   - `update()`에서 `readState()`가 실패하면 `writeCommand()`만 부르고 돌아간다(사본 `ruckig/backup_before_ruckig/src/mpc_target_controller.cpp:94-98`).
   - 위치 방식에서는 추종기가 한 주기 멈추고 직전 위치 명령이 그대로 다시 나간다. 움직이는 중이면 그 1 ms에 명령 속도가 0으로 꺾인다. FCI의 가속도·저크 검사(`joint_motion_generator_*_discontinuity`)에 걸릴 수 있다.
   - 주석 "지난 토크를 그대로 유지"(같은 파일 :95)는 토크 방식 기준이다.
   - 고칠 방향(안): 위치 방식에서는 상태와 상관없이 추종기를 한 주기 진행하거나(추종기는 측정값을 쓰지 않는다), 멈춤 상태로 바꿔 감속시킨다. Ruckig 판에도 같은 경로가 있는지 함께 본다.

## 9. ⑤ 실시간 연결 "live" 사용법 (2026-11-19 추가, 바꾸기 전 사본 `backup_20261119_before_live/`)

```bash
# 실물: 브리지(③과 같은 설정, 로봇 시계) + 게이트웨이. 목표는 메인 PC 가 도메인 42 /mpc/joint_trajectory 로 보낸다.
~/franka_ws/run/run_real_step3.sh --execute 5 [--duration 120] [--main-ip <MAIN_PC>]
# 가짜 하드웨어 점검 (로봇 ping 이 응답하면 거부, use_robot_time false)
~/franka_ws/run/run_real_step3.sh --execute 5 --fake [--duration 90] [--session <날짜시각>_live]
# 인자 없이: 계획만 출력
```

- **사전 점검, "시작" 확인, 정지 순서, 판정은 기존 것과 같다.**
  - 사전 점검: realtime 커널, 컨테이너, 남은 프로세스(게이트웨이 포함), 로봇 ping, eno1 ksoftirqd.
  - 정지 순서: 정지 1/3 브리지 비활성화 → 2/3 확인 → 3/3 launch INT.
  - 판정: `analyze_step3.py`.
- **⑤에서 다른 점**
  - target_source를 띄우지 않는다.
  - 브리지를 켠 뒤 게이트웨이를 띄운다. 게이트웨이는 `taskset -c 0-10,12-15`, 보통 우선순위, 제어 쪽 도메인 41 + 네트워크 쪽 도메인 42다.
  - 게이트웨이 프로필은 결과 폴더의 `profiles/`에 만든다(`c6/T2/make_t2_profiles.sh`, 유선 카드 주소와 `--main-ip`).
- **시간:** `--duration` S는 launch 전체 시간이다. 목표를 기다리는 시간은 S − 25 s다(기본 120 → 95 s). 목표가 안 오면 브리지는 지금 자세를 유지한다. 시간이 끝나면 기존 정지 순서로 끝내고, 게이트웨이는 launch INT 뒤에 INT로 내린다.
- **결과:** `_real_results(_fake)/<세션>/5_live_ruckig/`
  - `run.log`, `launch.log`, `gw_live.log`, `gw_live.csv`(+ `.summary.txt`: 받은 수, 넘긴 수), `profiles/`, `bag_<시각>/`.
  - 모든 단계의 bag 폴더 이름이 이제 `bag_<시각>`이다(이름 겹침 방지).
- **분석:** `python3 -I analyze_step3.py <결과 폴더>/bag_<시각>`.
  - 게이트웨이 넘김 수는 `gw_live.csv.summary.txt`의 `forwarded`, 브리지 받은 수는 debug [36]으로 비교한다.
- **메인 PC 쪽:** `controller_dev/c6/T2/MAIN_PC_STEPS.md`(환경과 프로필은 T2와 같다).

## 10. 종료 코드 (2026-11-20, `draft_script_fixes.diff` 적용 뒤. 바꾸기 전 사본 `backup_20261120_before_sigfix_134403/`)

| 코드 | 뜻 | 정지 순서 |
|---|---|---|
| 0 | 정상으로 끝남 (정지 2/3 확인됨) | 돎 |
| 1 | 인자 오류 (`--duration` 정수 아님·너무 짧음 포함: ⑤ ≥ 30 s, ①-④ ≥ 25 s, ⓪ ≥ 5 s) | launch 전 |
| 2 | 결과 폴더가 이미 있음 | launch 전 |
| 3 | 자동 점검에서 멈춤 | launch 전 |
| 4 | "시작" 입력이 아님 | launch 전 |
| 5 | ⑤ 게이트웨이가 뜨지 않음 | 돎 |
| 6 | 제어기를 켜지 못함 (spawner 실패) | 돎 |
| 7 | 정지 2/3 확인 안 됨 (rc≠0, inactive 아님, 새 오류). 5, 6, 8 이 먼저 | 돎 |
| 8 | 로봇 반사 정지, 충돌 감지 (launch.log 에 `aborted by reflex! ["cartesian_reflex"]` 또는 `"joint_reflex"`). run.log `reflex:` 줄, exit 파일 끝에 ` reflex(<이름>)`. 5, 6 이 먼저. 2026-11-20 밤 추가 | 돎 |
| 9 | `--home-in-bridge` 에서 home 이동 실패 (브리지 `home failed`: 시간 초과·Ruckig 오류·상태 NaN·사양 한계, 또는 이동 중 launch.log 새 오류, 또는 40 s 안에 `home arrived` 없음). 목표를 기다리지 않음. 5, 6, 8 이 먼저, 7 보다 먼저. 2026-11-21 추가 | 돎 |
| 129 / 130 / 143 | HUP / Ctrl-C / TERM. launch 뒤면 목표 발행기 INT → 정지 1/3·2/3 → 3/3 launch INT → (⑤) 게이트웨이 INT → bag 종료 뒤 이 코드로 끝남. launch 전이면 bag 만 끄고 끝남 | 돎 (launch 뒤) |

- 끝날 때마다 `<결과>/<세션>/exit_<단계>.txt` 에 `EXIT=<코드> <시각> <결과 폴더 또는 ->` 한 줄 (이미 있으면 `exit_<단계>_<시각>.txt`).
- 반사 정지 판정(코드 8, 2026-11-20 밤, 백업 `backup_20261120_220554_before_reflex/`): launch.log 의 libfranka 줄 `motion aborted by reflex! [...]` 의 이름만 본다.
  충돌 감지(`cartesian_reflex`, `joint_reflex`)만 8. 다른 이름(`communication_constraints_violation`, `joint_motion_generator_acceleration_discontinuity` 등)은
  `reflex: 반사 정지 있음, 충돌 감지 아님 (...)` 줄만 남기고 코드는 그대로(대개 7). robot_state 는 반사 정지 뒤 멈춘 상태(robot time 고정, mode 2, 오류 0)를
  계속 내므로 판정에 쓰지 않고, 로봇 모드 줄에 `로봇 시간 멈춤 X s (HH:MM:SS 부터)` 만 덧붙인다. 확인: 20261120_182324 → 8, 202059·174451 → 0,
  020006(가속도 불연속 반사) → 충돌 아님 줄, 가짜 ⑤ `_real_results_fake/20261120_220735_fakereflex0` → 0.
- 신호 경로의 정지 2/3 확인 실패는 코드 7 이 아니라 신호 코드로 끝난다(run.log 의 `정지 2/3:` 줄로 본다).
- `kill -9`(KILL)는 잡을 수 없다. 이때는 정지 순서가 없으니 쓰지 않는다.
- 2026-11-20 가짜 ⑤ 점검: Ctrl-C 130, TERM 143, 정상 0 에서 정지 순서와 남은 프로세스 0 확인 (`_real_results_fake/20261120_1344*_sigA`, `_sigB`, `_sigC`).

## 11. 대기 줄이기와 소음 대책 옵션 (2026-11-20 17:2x, 백업 `controller_dev/backup_20261120_172346_before_noiseA/`)
- 대기: bag -> launch 1 s, launch 뒤 브로드캐스터 켜짐 줄 + 1 s(최대 12 s), ⑤ 목표 멈춘 뒤 1 s, bag 닫기 전 1 s, 로봇 모드 확인은 bag 마지막 10 s 만.
- `--bridge-smooth` (③⑤): `ruckig_velocity_fit: 4` + `ruckig_post_filter: 14` (명령 30 Hz 위 가속도 약 -90 %, 지연 +15 ms).
- 느린 모드 속도 상한: `--vel-scale 0.30` (가속도 4.0, 저크 4000 그대로). A 와 같이 쓰면 지연이 지금과 같거나 짧다.
- 자세히: `controller_dev/ruckig/offline/noise_1120/NOISE_FIX_1120.md`.
- Ruckig 저크 튐 수정(2026-11-20 17:37, 백업 `controller_dev/backup_20261120_173709_before_resetfix/`): `ruckig_generator.hpp` 대체 경로에서
  `otg_.reset()` 뒤 `update`. 연속 -111 실패 때 속도 2 배 한 주기(가속도 약 250 rad/s²)가 나던 것. 가짜 ⑤ (c) `20261120_173741_fakec2`: 코드 0, Ruckig 오류 0, 위반 0.
- 로봇 모드 확인 줄(`[로봇 모드] (마지막 10 s) …`): 2026-11-20 밤부터 로봇 시간이 끝에서 0.5 s 넘게 멈췄으면 `, 로봇 시간 멈춤 X s (HH:MM:SS 부터)` 를 덧붙인다.
- 반사 정지 → 종료 코드 8 (10절). 181842 의 "로봇 시간 건너뜀 333 ms" 는 정지 1/3 중 기록 누락으로 판정 영향 없음 (`controller_dev/night/skip333/SKIP333.md`).
- 메인 PC 쪽: real_run.sh 가 느린 모드 `--vel-scale` 을 `--smooth=V` 에 맞춰 0.30-0.90 으로 넘긴다(182324 는 0.85). 메인 PC 의 종료 코드 12 는 이 스크립트에 없다.
