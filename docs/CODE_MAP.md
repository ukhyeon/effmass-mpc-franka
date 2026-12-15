# 코드 지도

실행 입구는 **굵게** 적었다. 코드 파일은 머리에 짧은 설계 메모(역할, 입력·출력, 이유)가 있다.

## 메인 PC (`main_pc/`, effmass-mpc 폴더에 겹쳐 놓는다)

| 파일 | 역할 |
|---|---|
| **`goal1/scripts/real_run.sh`** | 실물 실행 한 번: MPC 시작, 제어 PC 단계 지시(ssh + tmux), 정지, 결과 정리 |
| `goal1/scripts/rp4_run.sh` | 두 PC 연결 위에서 MPC와 관절 상태 중계를 띄움 |
| `goal1/scripts/rp2_mpc_rt.py` | 60 Hz 실시간 MPC. 사람 비용(유효질량 / 균일), 실행 기록 |
| `goal1/scripts/g1_meff_gpu.py` | 사람 비용 GPU 커널: 간격, 가까운 부위, 유효질량 |
| `goal1/scripts/rp2_js_relay.py` | 관절 상태 중계(별도 프로세스, 공유 메모리) |
| `goal1/scripts/rp2_fake_robot.py` | 시험용 가짜 로봇(`real_run.sh --fake`) |
| `goal1/scripts/human_shoulder.py` | 어깨 구와 어깨 기준 유효질량(`--human-shoulder 1`) |
| `goal1/scripts/rp5_jump_filter.py` | 튀는 사람 프레임 거르기 |
| `goal1/scripts/rp5_base_exclude.py` | 로봇 받침대 위 사람 후보 제외 |
| `goal1/scripts/rp5_out_filter.py` | MPC 출력 저역 통과(시험 옵션, 공식 설정에서 끔) |
| `goal1/scripts/g1_run_human.sh` | 사람 노드 실행 환경(hrc_ws 쪽) |
| **`goal1/real/rp5_human_up.sh`** | 사람 쪽 켜기·끄기·상태: MPS, 인식, 사람 노드, 중계 |
| `goal1/real/rp5_sensing.sh` | 인식 시작(카메라 자세, 깨끗한 환경) |
| `goal1/real/rp5_mps.sh` | NVIDIA MPS 켜기·끄기 |
| `goal1/real/rp5_human_relay.py` | 사람 데이터 중계(별도 프로세스, 공유 메모리) |
| `goal1/real/rp5_human_check.py` | 사람 데이터가 오는지 빈도 확인 |
| `goal1/real/rp5_synth_human.py` | 카메라 없이 합성 사람 |
| `goal1/real/replay/rp5_replay_human.py` | 이전 실행의 사람 기록 재생 |
| `goal1/real/scenes/make_scenes.py` | 장면 만들기·점검(CPU) |
| **`goal1/real/analysis/set_table.py`** | README 비교 표(세트별, 세 세트 합침)를 csv에서 다시 냄 |
| **`goal1/real/analysis/block_table.py`** | README 길이 막힌 장면 표(기다린 간격, 왼 아래팔 사람 쪽 유효질량)를 csv에서 다시 냄 |
| `goal1/real/analysis/metrics_core.py` | 경로 지표 정의(비켜 간 거리, 한 번에 비켜 갔나, 멈춤) |
| `goal1/real/analysis/exp_ana.py` | 실행 기록 표(도착, 간격, 멈춤, 한계) |
| `goal1/real/analysis/set_pose.py` | 실행 기록에 사람 자세 이름 적기 |
| `env_check/scripts/run_isaac_ros.sh` | Isaac Sim python + ROS 2 경로로 실행 |
| `ws/src/effmass_robot/` | FR3 충돌 구별 역관성과 정기구학(numpy) |
| `ws/src/effmass_msgs/` | 사람 관성 상태 메시지 |

## 제어 PC (`control_pc/`, 제어 PC의 `~/franka_ws`에 놓는다)

| 파일 | 역할 |
|---|---|
| **`run/run_real_step3.sh`** | 제어 PC 실행·정지 순서(단계 0 홈 \~ 단계 5 실시간 연결). `real_run.sh`가 부름 |
| `run/analyze_step3.py` | 실행 뒤 bag 분석(추종, 한계, 시간) |
| `run/target_source.py` | 브리지 시험용 목표 발행(단계 1\~4) |
| `run_fake/run_fake_step3.sh`, `run_fake_step4.sh`, `analyze_step3_fake.py` | 로봇 없이 가짜 하드웨어 리허설 |
| `src/fr3_mpc_bridge/` | 브리지: 1 kHz ros2_control 컨트롤러, Ruckig 계획 모드 |
| `src/c6_gateway/` | 게이트웨이: 네트워크 도메인 42 ↔ 로컬 도메인 41 |
| `latency/e2e_ctrl_ana.py` | 반응 지연의 제어 PC 구간 분석 |
| `profiles/make_t2_profiles.sh` | 두 PC 연결의 DDS 프로필 3개를 템플릿에서 만듦(단계 5가 결과 폴더마다 부름) |
| `docs/CONTROL_PC_GUIDE.md`, `BRIDGE_WALKTHROUGH.md` | 제어 PC 안내와 브리지 코드 따라 읽기 |
| `docs/ENABLE_PLAN.md`, `ENABLE_E2E.md` | 계획 모드와 시간 꼬리표 기록을 켜고 되돌리는 법 |

## 데이터, 설정, 그림

| 파일 | 내용 |
|---|---|
| `main_pc/goal1/real/analysis/data/real_sets_tcp.csv` | 실물 실험 세 세트 10회의 손끝 경로, 목표 번호, MPC 간격(사람 데이터 없음) |
| `main_pc/goal1/real/analysis/data/block_tcp.csv` | 길이 막힌 장면 2회의 손끝 경로, 목표 번호, MPC 간격, 왼 아래팔까지 MPC 간격과 그 사람 쪽 유효질량(사람 자세 없음) |
| `main_pc/goal1/real/scenes/scene_main_1.json` | 실물 실험 세트 장면(목표 A, 통과점 V, 목표 B) |
| `main_pc/goal1/real/scenes/scene_C1k_rp5floor.json` | `rp4_run.sh`의 기본 장면(c1k) |
| `main_pc/goal1/real/switches/*` | MPC·브리지 스위치 파일([EXPERIMENT_OPTIONS.md](EXPERIMENT_OPTIONS.md)) |
| `main_pc/goal1/config/real_slowc_i3.yml` | 실물 MPC 프로파일(공식) |
| `main_pc/goal1/config/real_slowc_i3_hold0.yml` | 위 프로파일에서 `human_loss_hold_s`만 0.0. 길이 막힌 장면에 씀([EXPERIMENT_OPTIONS.md](EXPERIMENT_OPTIONS.md) 5절) |
| `main_pc/goal1/config/real_slowc_acc10.yml` | 사람 없는 실행의 옛 기본 프로파일 |
| `main_pc/goal1/config/live_frame_rp5.yml` | 카메라 → 로봇 좌표 변환 틀 |
| `main_pc/goal1/config/base_exclude.yaml` | 받침대 제외 구역 |
| `main_pc/goal1/config/*.example` | 주소·명령(`hosts.env`), 실행 설정(`h1_choice.env`), DDS 프로필 예시 |
| `main_pc/goal1/data/iso_15066.example.json` | 부위별 기준 유효질량 형식 예시 |
| `main_pc/goal1/data/iso_ref_override.json` | 어깨 기준 유효질량 |
| `main_pc/goal1/data/shapes_v2_shoulder.json` | 사람 형상(캡슐) 정의 |
| `control_pc/switches/BRIDGE_PLAN_ON` | 브리지 계획 모드 설정 |
| `control_pc/profiles/*.xml.template` | 게이트웨이, 제어 PC 네트워크 도구, 메인 PC의 DDS 프로필 틀(주소 자리 표시) |
| `media/live_effmass_A.gif` | 실물, 실제 사람, 유효질량 회피 |
| `media/compare_A.gif` | 실물, 같은 사람 자세에서 유효질량(왼쪽)과 균일(오른쪽) 비교 |
| `media/block_A.gif` | 실물, 길이 막혔을 때 두 방식이 기다린 자리 |
| `media/sim2real_scatter.png` | 통과별 실물 대 SIL 산점도 |
| `media/system_architecture.png` | 시스템 구성 |
| `media/stop_test.png` | 움직이는 중 계획이 끊겼을 때 관절 4의 정지(지금 브리지와 옛 브리지) |
| `docs/ENGINEERING_NOTES.md` | 하위 제어기 시험: 움직이는 중 계획이 끊겼을 때의 정지 |
