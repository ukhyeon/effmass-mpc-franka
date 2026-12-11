# 실험 옵션과 공식 설정

실물 실험 세트(2026-12-11)에 쓴 설정이다. 옵션을 빼면 각 프로그램은 옛 동작을 그대로 한다. 값을 바꿔 시험하던 옵션도 함께 적었다.

## 1. 실행 명령 (메인 PC)

```bash
U="--method uniform --eta-max 0.25 --other-d-base 0.10 --other-k-gain 0"
E="--method effmass --eta-max 0.25 --other-d-base 0.10 --other-k-gain 0.10"
# 유효질량, 실제 사람
main_pc/goal1/scripts/real_run.sh main_pc/goal1/real/scenes/scene_main_1.json 20 --human $E --pose none \
  --speed 0.5 --smooth --e2e --plan-pub --leg-timeout 15 --trial 1
# 균일, 같은 사람 기록 재생
main_pc/goal1/scripts/real_run.sh main_pc/goal1/real/scenes/scene_main_1.json 20 --human-replay <유효질량 실행>_human.npz $U --pose none \
  --speed 0.5 --smooth --e2e --plan-pub --leg-timeout 15 --trial 2
```

| `real_run.sh` 옵션 | 공식 값 | 뜻 |
|---|---|---|
| `--method` | uniform / effmass | 회피 방식. 균일은 유효질량 증가 k = 0 |
| `--eta-max` | 0.25 m | 이격 구역 두께 상한 |
| `--other-d-base`, `--other-k-gain` | 0.10 m, 0 / 0.10 | 팔 외 부위의 기본 이격과 증가 |
| `--speed` | 0.5 m/s | 손끝 속도 목표(프로파일 사본에 반영, 브리지 속도 배율도 이 값에서 정함) |
| `--smooth` | 켬 | 기준 속도 제한기 `--lim-ref cmd --lim-v 0.5` (MPC 출력의 떨림을 줄임) |
| `--e2e` | 켬 | 시간 꼬리표 기록. 반응 지연 측정용([LATENCY.md](LATENCY.md)) |
| `--plan-pub` | 켬 | 목표 메시지에 0.5 s 안의 계획 점을 함께 보냄(브리지 계획 모드가 씀) |
| `--leg-timeout` | 15 s | 한 목표 구간의 최대 시간 |
| `--human-replay` | 균일 회만 | 이전 실행의 사람 기록을 받은 시각대로 다시 넣음 |

## 2. MPC 옵션 (`goal1/config/h1_choice.env`의 `MPC_EXTRA`)

| 옵션 | 공식 값 | 뜻 |
|---|---|---|
| `--hsel topk --hsel-k 3 --hsel-every new` | | 사람 비용에 쓸 사람 분절을 충돌까지 시간이 짧은 3개로 고름(새 사람 기록마다) |
| `--human-jump-filter 1 --hjf-mode anchor` | | 몸통이 튀는 사람 프레임을 버리고 마지막 믿을 만한 몸을 씀 |
| `--human-vel-clean 1` | | 사람 분절 속도를 자르고, 걸러 낸 기록에서는 0으로 둠 |
| `--human-d-base` | 0.10 m | 팔의 기본 이격 |
| `--human-field 1 --hf-wt 100` | | 위험 필드와 그 세기 W |
| `--infeas-escape 1` | | 해가 없는 주기에 측정 상태가 자기 충돌 여유 안이면, 관절을 자기 충돌이 줄어드는 쪽으로 조금 옮김 |
| `--human-base-exclude goal1/config/base_exclude.yaml` | | 로봇 받침대 위의 사람 후보 제외 |
| `--human-shoulder 1` | | 어깨 구 추가, 어깨 기준 유효질량 3 kg |
| `--human-robot-exclude link0,link1` | | 사람 비용에서 뺀 로봇 링크 |
| `--rec-plan 1` | | 계획 기록 |
| `--arrive-pos-tol` | 0.05 m | 도착 판정 거리 |
| `--human-mass-mode` | human | 사람 쪽 유효질량만 씀(`MASS_MODE=human`) |

공식 세트는 사람 쪽을 `HU_SENSING=fx goal1/real/rp5_human_up.sh start`로 켰다. `HU_SENSING=fx`는 처리 시간을 줄인 인식 사본(`goal1/sensing_fx/`, 이 저장소에 없음)을 쓰고, 카메라 → 로봇 정합 파일은 `h1_choice.env`의 `CAMERA_POSE`로 줬다(설치마다 다르며 넣지 않음).

그 밖의 `h1_choice.env` 값은 `MPS=1`, `SENSING_MPS_THREADS=50`(인식의 GPU 몫 50 %), `SKIP_LATE=1`(늦은 주기 건너뜀), `PROFILE=goal1/config/real_slowc_i3.yml`이다.

## 3. 스위치 파일

파일이 있으면 켜지고, 없으면 옛 동작을 한다. 공식 설정은 모두 켬이다.

| 파일 | 내용 | 켜면 |
|---|---|---|
| `main_pc/goal1/real/switches/MPC_PHASE_LOCK` | 빈 파일 | MPC 60 Hz 박자를 사람 기록 도착에 맞춤(`--phase-lock 1`) |
| `main_pc/goal1/real/switches/MPC_PUB_FIX` | 12 | 목표를 주기 시작 + 12 ms 전에는 내보내지 않음(`--pub-fix-ms 12`). 발행 간격이 고르게 된다 |
| `main_pc/goal1/real/switches/MPC_CPUS` | 4,5,10,11 | MPC와 관절 상태 중계를 이 CPU에 묶음(`taskset`). PC마다 다시 정한다 |
| `main_pc/goal1/real/switches/BRIDGE_ACC` | 8.0 | 제어 PC 브리지 가속도 상한(rad/s², 기본 4.0) |
| `control_pc/switches/BRIDGE_PLAN_ON` | 아래 표 | 브리지 계획 모드. 제어 PC의 `~/franka_ws/switches/`에 둔다 |
| `~/franka_ws/switches/E2E_ECHO_ON` (제어 PC) | 빈 파일 | 시간 꼬리표 메아리 기록. `real_run.sh --e2e`가 같은 일을 하므로 파일은 없어도 된다 |

`BRIDGE_PLAN_ON`의 줄:

| 키 | 값 | 뜻 |
|---|---|---|
| `plan_mode` | A2 | 매 1 ms 주기에 "지금 + plan_lead" 시각의 MPC 계획 상태를 Ruckig 목표로 씀 |
| `plan_lead` | 0.1 | 계획에서 0.1 s 앞의 상태, Ruckig 도착 시간 0.1 s |
| `plan_p0v` | true | 계획의 첫 점과 그 속도만 씀 |
| `ruckig_velocity_fit` | 2 | 목표 속도를 차분으로 구함 |
| `ruckig_post_filter` | 18 | 명령에 18 주기(18 ms) 삼각 이동 평균 |

## 4. 시험했지만 공식 설정에 넣지 않은 옵션

| 옵션 | 무엇을 시험 | 상태 |
|---|---|---|
| `rp2_mpc_rt.py --out-lpf` (`rp5_out_filter.py`) | MPC 출력 저역 통과 | 로봇이 느려져 쓰지 않음. 기준 속도 제한기로 대신 |
| `real_run.sh --fast` | 높은 저크로 빠르게 | 실물 세트에 쓰지 않음 |
| `real_run.sh --field-a`, `--meff-parts`, `--vel-ema`, `--horizon` | 위험 필드 모양, 유효질량을 쓸 부위, 사람 속도 평균, MPPI 지평 | 시험용. 기본값 유지 |
| `real_run.sh --home-in-bridge` | 홈 이동을 브리지가 맡음 | 공식 세트는 쓰지 않음(제어 PC 단계 0으로 홈) |
| 사람 노드·인식의 겹쳐 돌리기 | 보디 트래킹과 몸 모델을 겹쳐 실행 | 더 느려져 쓰지 않음 |

결정되면 공식 설정으로 올리거나 지운다.
