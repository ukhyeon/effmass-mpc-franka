# e2e echo 기록 켜기 · 되돌리기 · 분석 (제어 PC, 2026-11-30 밤 S4)

메인 PC S1 이 내는 `/mpc/e2e_echo`(도메인 42, Float64MultiArray, 초)를 ⑤ 실행 bag 옆에 하나 더 기록하고,
이 PC 시계만으로 구간별 지연을 잰다. 실행 중인 원본은 바꾸지 않았다(아래 "켜기"를 실행해야 바뀐다).

| 파일 | 뜻 |
|---|---|
| `~/franka_ws/night1130/run_real_step3.sh` | 원본 + `--e2e-echo` (기본 꺼짐). 원본과의 차이: `run_real_step3.e2e.diff` (41줄) |
| `~/franka_ws/night1130/run_real_step3.orig_20261130.sh` | 오늘 밤 원본 사본 (md5 `6483037f5590b5033eff6d778ef0ecc0`) |
| `~/franka_ws/latency/e2e_ctrl_ana.py` | 분석 (읽기만) |
| `~/franka_ws/switches/E2E_ECHO_ON` | 스위치 파일. 있으면 ⑤ 에서 켜짐 (메인 PC real_run.sh 를 고치지 않아도 됨) |

## 켜기 (한 줄, 제어 PC 에서. ⑤ 가 돌고 있지 않을 때)
```bash
! pgrep -f '^(/usr)?(/bin/)?bash [^-][^ ]*run_real_step3[.]sh' >/dev/null && [ "$(md5sum < ~/franka_ws/run/run_real_step3.sh | cut -d' ' -f1)" = 6483037f5590b5033eff6d778ef0ecc0 ] && cp -p ~/franka_ws/run/run_real_step3.sh ~/franka_ws/night1130/backup_run_real_step3_$(date +%Y%m%d_%H%M%S).sh && cp ~/franka_ws/night1130/run_real_step3.sh ~/franka_ws/run/run_real_step3.sh && touch ~/franka_ws/switches/E2E_ECHO_ON && echo ENABLED || echo "NOT ENABLED (running, or original changed since 11-30 night)"
```
- 실행 중이면(bash 는 돌면서 스크립트를 읽음. `bash ./run_real_step3.sh ...` 프로세스로 판단, 가짜 스크립트로 확인함) 또는 원본이 오늘 밤 이후 바뀌었으면 아무것도 하지 않고 `NOT ENABLED`.
- 확인: `grep -c e2e-echo ~/franka_ws/run/run_real_step3.sh` 가 1 이상, 실행 뒤 run.log 에
  `e2e echo bag start (switch file ...)` 와 `e2e echo bag closed: e2e_echo_bag_<HHMMSS>, message_count:N`.

## 되돌리기 (한 줄)
```bash
! pgrep -f '^(/usr)?(/bin/)?bash [^-][^ ]*run_real_step3[.]sh' >/dev/null && cp ~/franka_ws/night1130/run_real_step3.orig_20261130.sh ~/franka_ws/run/run_real_step3.sh && { [ -e ~/franka_ws/switches/E2E_ECHO_ON ] && mv ~/franka_ws/switches/E2E_ECHO_ON ~/franka_ws/switches/E2E_ECHO_ON.off_$(date +%H%M%S); true; } && md5sum ~/franka_ws/run/run_real_step3.sh
```
- md5 가 `6483037f5590b5033eff6d778ef0ecc0` 이면 원본으로 돌아간 것. 스위치 파일은 지우지 않고 이름만 바꾼다.

## 켜지면 달라지는 것 (⑤ 만)
- 프로필을 만든 직후(게이트웨이 시작 전) 두 번째 `ros2 bag record` 를 띄운다:
  도메인 42, `ROS_LOCALHOST_ONLY=0`, `FASTRTPS_DEFAULT_PROFILES_FILE=<결과>/profiles/fastdds_c6_net_tools.xml`
  (유선 카드 + 127.0.0.1 만, traj_sender.py 와 같은 방식), 토픽 `/mpc/e2e_echo` 하나만, timeout 은 본 bag 과 같음.
- 결과: `<결과>/e2e_echo_bag_<HHMMSS>/`, `<결과>/e2e_echo_bag.log`. 이름을 `bag_` 로 시작하지 않게 해서 `bag_*` 를 찾는 도구가
  본 bag 대신 이것을 집지 않게 했다.
- 끄기: 원래 `stop_bag` 의 `pkill -INT -f "ros2 bag record"` 가 두 bag 을 같이 끈다. 그 뒤 기다리고 메시지 수를 run.log 에 한 줄.
- 기존 bag(도메인 41)의 토픽·브리지 설정·정지 순서·종료 코드는 그대로. `--e2e-echo` 를 ⑤ 아닌 단계에 주면 코드 1, 스위치 파일은 ⑤ 에서만 본다.

## 분석
```bash
# 제어 PC 에서 (결과: ~/franka_ws/latency/e2e_out/<세션>_e2e_ctrl.json)
python3 -I ~/franka_ws/latency/e2e_ctrl_ana.py ~/franka_ws/franka_ros2/_real_results/<stamp>_main_c1k
# 메인 PC 에서 한 줄로 json 받기 (제어 PC 에는 파일을 남기지 않음)
ssh <CTRL_USER>@<CTRL_PC> "python3 -I ~/franka_ws/latency/e2e_ctrl_ana.py ~/franka_ws/franka_ros2/_real_results/<stamp>_main_c1k --stdout" > e2e_ctrl_<stamp>.json
```
- 실물 bag 기준 약 20 s (robot_state 6만 줄 읽기). 기존 분석 흐름은 바꾸지 않았다(위 한 줄을 e2e_ana.py 앞에 부르면 됨).
- json: `segments.<이름>` = `n, mean, p50, p95, p99, min, max` (ms), `definition`. 이 PC 시계만 쓴다.

| 이름 | 정의 |
|---|---|
| `net_rtt` | (echo bag 받은 시각 − t_js_ctrl) − d_js_to_pub. 한쪽 `net_one_way_est` = ÷2 (대칭 가정) |
| `js_stamp_to_echo_rx` | echo 받은 시각 − t_js_ctrl (MPC 시간 포함) |
| `main_d_js_to_pub`, `main_d_cap_to_pub` | echo [3], [4] 그대로 (메인 시계 길이, NaN 줄 수는 `nan_rows`) |
| `loop_js_stamp_to_gw_recv`, `net_rtt_via_target`, `echo_rx_minus_gw_recv` | echo 의 t_pub_main 이 목표 `header.stamp` 와 0.5 ms 안에서 같을 때만(짝 50 % 이상). 목표가 실제로 게이트웨이에 닿은 시각으로 같은 계산 |
| `gw_recv_to_pub` | 게이트웨이 안 |
| `gw_pub_to_bridge_use`, `gw_recv_to_bridge_use` | 브리지가 그 목표를 쓴 주기(debug d0 − d45) |
| `target_recv_to_cmd` | 게이트웨이 받은 시각의 목표 꺾은선 → 브리지 위치 명령(debug d[69-75], 스무딩 뒤). 2 s 창 0.5 s 간격, 창마다 RMS 최소 지연(0-150 ms, 1 ms), 백분위는 창들 위. `whole_window_ms` = 전체 한 창 |
| `target_recv_to_robot_qd` | 같은 방법, robot_state q_d (실물만, 명령 + 1 주기) |
| `cmd_to_motion` | q_d → 측정 q (robot_state 1 kHz, 0-40 ms). 가짜는 debug 100 Hz |

- 메인 PC 쪽 확인 사항: `t_js_ctrl` 은 `/c6/joint_states` 의 header.stamp 그대로여야 한다(게이트웨이는 header 를 바꾸지 않고 넘김,
  stamp = 이 PC ros2_control update 시각). `net_rtt` 이 음수면 이 값이나 d_js_to_pub 정의가 어긋난 것(`echo_check.negative_rtt`).

## 시험 결과 (로봇 꺼짐, 2026-11-30 23:07-23:24)
- 조건: ping <ROBOT_IP> 무응답(시작·끝). 시험용 사본 `test/run_test_copy.sh` = 위 사본에서 도메인 41→77, 42→78, 유선 카드→lo,
  메인 PC→127.0.0.1, 스위치 파일→`test/E2E_ECHO_ON_TEST` 만 바꾼 것. 게이트웨이 로그 `transports: c6_ctrl udp=127.0.0.1 +shm | c6_net udp=127.0.0.1 +shm`.
  (시험 사본의 run.log 문구 "domain 42" 는 글자만 그대로이고 실제는 78.)
- 목표: 오늘 실물 `20261130_214708_main_c1k` bag 의 목표 1798 개를 받은 시각대로 다시 보냄(앞에 4 s 다가가기 241 개) +
  가짜 echo (`test/echo_sender.py`, 컨테이너 안에서 stdin 으로 실행, d_cap 은 다가가기 NaN·재생 0.040).
- 결과 폴더: `~/franka_ws/franka_ros2/_real_results_fake/night1130_{on_231928,off_232121,switch_232223}/5_live_ruckig`

| 시험 | 종료 | echo bag | 비고 |
|---|---|---|---|
| on (`--e2e-echo`) | EXIT=0 | 2039/2039 | 남은 프로세스 1 = 시험 발행기(종료 늦음, 고침). launch INT 때 joint_state_publisher rclpy 예외 1 (11-20 sigB 가짜에도 있던 것, switch 에선 없음) |
| off (옵션 없음) | EXIT=0 | 없음 | 파일 목록·controllers.yaml 이 on 과 같고 e2e 파일만 없음. run.log 는 e2e 두 줄만 다름 |
| switch (스위치 파일) | EXIT=0 | 2039/2039 | run.log `e2e echo bag start (switch file ...)`, 남은 프로세스 없음 |

- 꺼짐 = 원본: 계획 출력(인자 없음, 142줄)이 원본과 바이트까지 같음. `--e2e-echo` 면 한 줄 추가. (실행 모드에서 원본 스크립트를
  돌려 비교하는 것은 권한에서 막혀 하지 않았다 → 위 off 실행과 diff 로 대신.)
- 분석 (fake on, ms, p50 / p99): net_rtt 0.53 / 0.65 (루프백, 양수), net_rtt_via_target 0.45 / 0.55, 짝 2039/2039,
  gw_recv→bridge_use 0.42 / 1.09, target_recv→cmd 29 / 46 (창 62), cmd→motion 1 / 1 (가짜는 명령 = 위치).
- 오늘 실물 폴더(echo 없음): target_recv→cmd 29 / 36 (창 54, 전체 한 창 값은 json), robot q_d 30 / 36, cmd→motion 3 / 4,
  gw_recv→bridge_use 0.58 / 1.09. 11-20 `seg_latency.py` 값(28-38 ms, 2-3 ms)과 같은 범위. 네트워크 구간은 "echo 없음" 메모.
