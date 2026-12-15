# 설치, 실행 순서, 안전과 정지 순서

주소와 사용자 이름은 변수로 적었다. `<CTRL_PC>`는 제어 PC 주소, `<CTRL_USER>`는 제어 PC 사용자, `<ROBOT_IP>`는 로봇 주소, `<MAIN_PC>`는 메인 PC 주소, `<CTRL_WIRED_IF>`는 제어 PC에서 메인 PC 쪽 유선 카드 이름이다.

## 1. 메인 PC 설치

Ubuntu 22.04, NVIDIA GPU, ROS 2 Humble 환경이다.

1. [effmass-mpc](https://github.com/ukhyeon/effmass-mpc)를 `~/effmass_mpc`에 받는다. 그 README의 실행 환경(Isaac Sim 4.5의 python, GPU MPC 라이브러리 cuRobo, NVIDIA Warp)을 갖춘다. MPC는 Isaac Sim의 python으로 돌지만 시뮬레이터 화면은 쓰지 않는다.
2. 이 저장소의 `main_pc/`를 그 위에 겹쳐 놓는다: `rsync -a main_pc/ ~/effmass_mpc/`.
3. `~/effmass_mpc/ws`에서 `effmass_msgs`(사람 데이터 메시지)와 `effmass_robot`(FR3 충돌 구별 역관성)을 `colcon build` 한다.
4. FR3 v2.1 로봇 설정을 `goal1/fr3v2_1/`에 만든다. 로봇 설정은 franka_description 2.9.0의 xacro로 만든 URDF와 충돌 구 목록이다. 타사 자산에서 나온 것이라 넣지 않았다.
5. `goal1/config/hosts.env.example`을 `goal1/config/hosts.env`로 복사해 채운다. 이 파일은 저장소에 넣지 않는다.
   - `CONTROL_PC=<CTRL_USER>@<CTRL_PC>`
   - `FASTDDS_MAIN_PC_XML`: `goal1/config/fastdds_main_pc.xml.example`에 주소를 채운 사본
   - `HUMAN_PERCEPTION_*`, `HRC_WS`: 사람 인식을 켜는 명령, 그 프로세스를 찾는 문자열, 인식 래퍼, 작업공간 위치
6. `goal1/config/h1_choice.env.example`을 `goal1/config/h1_choice.env`로 복사한다. 실행 설정(MPS 몫, 프로파일, MPC 옵션, 질량 모드)이며 예시는 2026-12-11 실물 실험 세트의 값이다.
7. 사람 데이터는 [human_interface.md](human_interface.md)의 형식으로 넣는다. 공개된 인식 코드는 [hrc_ws-public](https://github.com/ukhyeon/hrc_ws-public)에 있고, 설치 순서는 그 저장소의 [SETUP.md](https://github.com/ukhyeon/hrc_ws-public/blob/main/SETUP.md)에 있다. 이 실험에 쓴 인식 사본(`HU_SENSING=fx`)과 사람 노드(`effmass_human` 패키지, `g1_run_human.sh node`가 부름)는 공개하지 않았다. 사람 노드는 SMPL-H 몸 모델 파일이 필요하다(라이선스 때문에 넣지 않음).
8. 다른 위치에 설치했으면 `EFFMASS_ROOT`에 effmass-mpc 폴더를 준다(기본 `~/effmass_mpc`). 프로파일(`goal1/config/real_slowc_*.yml`)의 `robot_cfg` 경로는 이 변수를 읽지 않으므로 직접 고친다.
9. `main_pc/goal1/real/switches/MPC_CPUS`의 CPU 목록(4,5,10,11)은 이 실험의 PC 기준이다. 다른 PC에서는 고치거나 파일을 지운다.

## 2. 제어 PC 설치

실시간 커널과 Docker 환경이다.

1. Franka의 [franka_ros2](https://github.com/frankaemika/franka_ros2) v2.7.1을 Docker(컨테이너 이름 `franka_ros2`)로 설치한다(시험한 판, Ruckig는 `ros-humble-ruckig` 0.9.2). PREEMPT_RT 커널과 FCI 사용 설정은 Franka 문서대로 한다. 호스트의 `~/franka_ws/franka_ros2`가 컨테이너의 `/ros2_ws/src`다.
2. 이 저장소의 `control_pc/`에서 `src/`를 뺀 나머지를 제어 PC의 `~/franka_ws/`에 놓고, `control_pc/src/`의 두 패키지는 `~/franka_ws/franka_ros2/`(컨테이너의 `/ros2_ws/src`)에 놓는다. 실행 스크립트가 브리지 설정을 `~/franka_ws/franka_ros2/fr3_mpc_bridge/config/`에서 읽기 때문이다. 그러면 `~/franka_ws/run/run_real_step3.sh`와 `~/franka_ws/profiles/make_t2_profiles.sh`가 생긴다. `real_run.sh`는 이 경로를 tmux 세션 "franka"에서 부른다.
3. 브리지와 게이트웨이(`control_pc/src/fr3_mpc_bridge`, `control_pc/src/c6_gateway`)를 컨테이너 안에서 빌드한다. 계획 모드(`BRIDGE_PLAN_ON`)를 켜면 실행 스크립트가 덧씌운 작업공간 `/ros2_ws/src/_plan_ws/install`을 찾는다. 두 패키지를 그 작업공간에도 빌드한다. 자세한 순서는 [control_pc/docs/ENABLE_PLAN.md](../control_pc/docs/ENABLE_PLAN.md)에 있다.
4. `control_pc/switches/BRIDGE_PLAN_ON`이 `~/franka_ws/switches/`에 있으면 계획 모드가 켜진다. 공식 설정은 켬이다.
5. 로봇 주소는 두 곳에 준다. 실시간 연결(단계 5)은 `ROBOT_IP=<ROBOT_IP>`를, 홈 자세 이동(단계 0, franka_bringup `example.launch.py`)은 `~/franka_ws/franka_ros2/franka_bringup/config/franka.config.yaml`의 `robot_ip`를 읽는다. 메인 PC 주소 `MAIN_IP`와 유선 카드 `WIRED_IF`는 환경 변수나 `--main-ip`로 준다.
6. 단계 5는 결과 폴더마다 `profiles/make_t2_profiles.sh <제어 PC 유선 주소> <메인 PC 주소> <폴더>`로 DDS 프로필 3개를 만든다. 메인 PC는 이 파일 대신 `main_pc/goal1/config/fastdds_main_pc.xml.example`에 주소를 채워 `FASTDDS_MAIN_PC_XML`로 준다. 단계 3·4(시험용 목표 재생)가 읽는 `CSV_DIR`의 csv는 넣지 않았다.

## 3. 실행 순서

1. **안전 점검:** 비상정지 버튼을 손 닿는 곳에 둔다. Franka Desk에서 관절 잠금을 풀고 FCI를 켠다. 작업 공간에 사람 외의 물체가 없는지 본다.
2. **제어 PC:** tmux 세션 "franka"를 열어 둔다. 실행은 메인 PC의 `real_run.sh`가 그 세션에 명령을 입력해 진행한다.
3. **사람 쪽 켜기(메인 PC):** `main_pc/goal1/real/rp5_human_up.sh start`. MPS, 사람 인식, 사람 노드, 중계를 순서대로 켜고 사람 데이터가 15 Hz 이상 오는지 확인한다. `status`로 상태를 본다.
   - 카메라 없이 시험할 때는 합성 사람(`rp5_synth_human.py`)이나 기록 재생(`replay/rp5_replay_human.py`)을 쓴다.
4. **실행(메인 PC):** [EXPERIMENT_OPTIONS.md](EXPERIMENT_OPTIONS.md)의 명령이다. `real_run.sh`가 다음을 차례로 한다.
   - 제어 PC 단계 0(홈 자세), 단계 5(브리지·게이트웨이·기록)를 켠다.
   - 사람 데이터 빈도와 GPU를 확인하고 MPC를 정한 시간만큼 돌린다.
   - 정지 순서를 마치고 결과를 `goal1/runs/`에 정리한다.
5. **끄기(메인 PC):** `rp5_human_up.sh stop`. MPC나 `real_run.sh`가 도는 동안에는 거부한다.

## 4. 안전과 정지 순서

- 실행 중에는 비상정지 버튼을 누를 수 있는 사람이 로봇 옆에 있다.
- 제어 PC 쪽 실행 중에는 ROS 명령줄 도구(`topic hz`, `topic echo`, `param get`, `control list_controllers`)를 쓰지 않는다. 실시간 루프와 겹쳐 로봇이 `communication_constraints_violation`으로 멈춘 일이 있다. 기록은 ros2 bag만 쓴다.
- 브리지는 단계 시작 전에 한 번만 켜고, 실행 중에 껐다 켜지 않는다.
- **정지 순서(`run_real_step3.sh`):**
  1. 목표 보내기를 멈춘다. 계획 모드(공식 설정)의 브리지는 마지막 계획을 받은 뒤 50 ms에 목표를 그 계획의 첫 점(속도 0)으로 바꾼다. 로봇은 이미 그 점을 지나 있어 그쪽으로 조금 되돌아간다. 0.1 s에는 가속도·저크 한계 안에서 감속해 선다. 계획 모드를 끄면 되돌아가지 않고, 0.1 s에 감속해 조금 더 간 자리에 선다.
  2. 명령을 쥔 컨트롤러(브리지)를 `switch_controllers --deactivate`로 끈다. 로봇의 제어 모드가 정상 종료된다.
  3. 컨트롤러가 꺼졌는지와 launch 로그의 새 오류(reflex, libfranka)를 확인한 뒤 launch를 내린다. 게이트웨이는 그 뒤에 내린다.
- 메인 PC에서 Ctrl+C는 MPC 프로세스에만 SIGINT를 보낸다. 제어 PC 쪽 정지 순서는 위와 같이 진행된다.
- 관절 상태가 이상하면 브리지가 멈춘다(`bad_state_stop_cycles`).
- 사람 근처 로봇 구 속도 상한은 설계값이며 표준 준수 주장이 아니다.
