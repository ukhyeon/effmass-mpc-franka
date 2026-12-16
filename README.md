> **English summary.** effmass-mpc-franka runs an effective-mass human-avoidance MPC with live human perception on a real Franka FR3 (main PC: perception + 60 Hz GPU MPC; control PC: gateway + 1 kHz ros2_control bridge).
> On the real robot, over three sets on two days with the same person posture in both methods, effective-mass avoidance moved 23.7 cm away from the no-person path versus 12.7 cm for uniform avoidance; when the path was blocked, it waited farther from the person's forearm (17.1–20.0 cm versus 12.4–13.4 cm), and a simulation fed with the same inputs reproduced the per-pass detour within 1.0 cm on average.
> Method and simulation studies are in [effmass-mpc](https://github.com/ukhyeon/effmass-mpc).

# effmass-mpc-franka: 실물 Franka FR3의 유효질량 사람 회피 MPC

effmass-mpc-franka는 유효질량 회피 MPC를 실시간 사람 인식과 함께 실물 Franka FR3에서 실행하는 구성이다.

[시뮬레이션 저장소: effmass-mpc](https://github.com/ukhyeon/effmass-mpc) · [석사 연구: human-robot-safety-system](https://github.com/ukhyeon/human-robot-safety-system) · [사람 인식: hrc_ws-public](https://github.com/ukhyeon/hrc_ws-public) · [이전 프로젝트: franka-depth-mppi](https://github.com/ukhyeon/franka-depth-mppi)

![실물 실행: 실제 사람 앞을 지나는 FR3](media/live_effmass_A.gif)

실제 사람 앞을 지나는 FR3다(유효질량 회피). 왼쪽은 카메라 영상과 인식한 몸, 오른쪽은 같은 순간의 실물 기록을 Isaac Sim에서 다시 그린 장면이다(주황 = 팔 부위별 유효질량 이격 구역, 빨간 선 = MPC가 계획한 앞으로 0.5 s의 손끝 경로).
오른쪽 장면의 왼쪽 위 상자는 그 순간 로봇에 가장 가까운 팔 부위, 로봇이 그 부위로 다가가는 방향의 유효질량, 간격이다. 값은 장면마다 바뀐다. 예를 들어 상자가 left forearm 7.7 kg이면, 왼 아래팔의 부위 질량(아래 문단) 2 kg보다 무거운 방향이라 이격 구역이 넓어진다. 아래 줄의 gain 0.10은 이격 구역을 넓히는 정도를 정하는 값(m)이고, 균일 회피의 두께 0.10 m와는 다른 값이다(3절).

로봇이 사람 옆을 지날 때 어디서 얼마나 떨어져야 하는지가 이 연구의 문제다. 로봇이 사람 몸의 한 곳을 어떤 방향으로 밀 때, 사람 쪽에서 함께 밀려 움직이는 질량을 유효질량이라 한다. 같은 곳이라도 미는 방향과 자세에 따라 값이 다르다.

유효질량이 안전 규격(ISO/TS 15066)이 그 부위에 정해 둔 질량(부위 질량)보다 큰 방향은, 부딪혔을 때 힘이 더 크게 걸릴 것으로 예상되는 방향이다. 그래서 그런 방향일수록 이격 구역을 두껍게 한다. 이 생각을 시뮬레이션에서 확인한 것이 [effmass-mpc](https://github.com/ukhyeon/effmass-mpc)이고, 이 저장소에는 그것을 실물에서 실행하는 구성과 결과가 들어 있다.

- **메인 PC 코드**: 60 Hz 실시간 MPC, 유효질량 비용 GPU 커널, 사람 데이터 연결, 실행 한 번을 맡는 실행 스크립트
- **제어 PC 코드**: 두 PC를 연결하는 게이트웨이, MPC 목표를 1 kHz 명령으로 바꾸는 ros2_control 브리지, 실행·정지 순서
- **실물 결과**: 같은 사람 자세에서 균일 회피와 유효질량 회피 비교(세 세트), 길이 막혔을 때 기다린 간격, 같은 입력의 시뮬레이션과 실물 비교, 구간별 반응 지연
- **결과 재현 데이터**: 실물 손끝 경로 csv와 아래 표를 다시 내는 스크립트

**용어** (이 문서에서 같은 뜻으로만 쓴다)

| 용어 | 뜻 |
|---|---|
| 균일 회피, 유효질량 회피 | 균일 회피는 방향과 상관없이 사람 부위 둘레에 같은 두께(0.10 m)의 이격 구역을 둔다. 유효질량 회피는 사람 쪽 유효질량이 부위 질량보다 클수록 이격 구역을 두껍게 하고(최대 0.25 m), 부위 질량보다 가벼운 방향에서는 균일 회피와 같은 0.10 m를 둔다. 이격 구역을 정하는 법 말고 나머지 설정은 두 방식이 같다(3절) |
| 통과 | 로봇 손끝이 목표 A에서 출발해 사람 팔 옆의 통과점을 지나 목표 B에 닿는 한 번. 로봇은 A → 통과점 → B → A를 되풀이하므로 실행 한 번(20 s)에 통과가 3\~4번 있다. 처음 통과만 홈 자세에서 출발한다 |
| 비켜 간 거리 | 그 통과에서 손끝 경로가 사람 없이 실행한 같은 통과의 경로에서 사람 반대쪽으로 가장 멀리 벗어난 거리 |
| 최소 간격 | 그 통과 동안 MPC가 본 가장 작은 간격. 간격은 로봇 충돌 구와 사람 캡슐 겉면 사이의 가장 짧은 거리다. 충돌 구는 로봇 모양에 맞춘 공의 반지름을 2 cm씩 키운 공이므로, 그 맞춘 공까지는 2 cm가 더 있다 |
| 실물 실험 세트 | 같은 장면에서 연달아 실행한 실물 실행 묶음. 유효질량 회피를 실제 사람 앞에서 1회 실행하고, 그 실행에서 기록한 사람 자세를 재생해 균일 회피를 1\~2회 실행한 뒤, 사람 없이 1회 실행한다. 세 세트를 실행했다 |
| 다가가기 | 길이 막힌 장면(1.3절)에서 로봇이 출발점에서 목표점 쪽으로 가는 한 번. 목표점에 닿지 못하면 6 s 뒤 끝나고, 로봇은 출발점으로 돌아가 다시 다가간다. 실행 한 번(31 s)에 다가가기가 다섯 번 끝났다. 첫 두 번은 사람이 들어오기 전이라 목표점에 닿아 6 s보다 일찍 끝났고, 사람이 선 뒤의 셋째\~다섯째 3번을 잰다 |
| 기다린 간격 | 다가가기가 끝난 순간, 사람 왼 아래팔에 가장 가까운 로봇 충돌 구에서 왼 아래팔 겉면까지의 MPC 간격(최소 간격과 같은 잣대) |
| SIL | software-in-the-loop. 실물 MPC 프로그램에서 만든 사본을 시뮬레이션 시간으로 한 단계씩 실행하고, 로봇은 명령 지연 모형으로 대신한다 |
| 명령 지연 모형 | SIL에서 MPC가 보낸 명령이 몇 주기 뒤 로봇 측정값에 나타나는지를 정한 모형 |

## 1. 결과

### 1.1 같은 사람 자세에서 두 방식 비교

| | 유효질량 회피 | 균일 회피 | 차이 |
|---|---|---|---|
| 비켜 간 거리 | **23.7 ± 2.1 cm** | 12.7 ± 2.3 cm | +11.0 cm |
| 최소 간격 | **18.3 ± 1.2 cm** | 9.5 ± 0.4 cm | +8.8 cm |

세 세트를 합친 값이다(유효질량 회피 6통과, 균일 회피 12통과).

- 유효질량 회피가 팔을 약 11 cm 더 크게 비켜 갔고 최소 간격은 약 2배였다.
- 통과마다 보아도 같다. 유효질량 회피의 여섯 통과(21.5\~26.3 cm)가 균일 회피의 열두 통과(9.2\~16.4 cm) 모두보다 크게 비켜 갔다. 최소 간격도 범위가 겹치지 않았다(16.7\~19.6 cm 대 8.9\~10.5 cm).
- 균일 회피는 매 통과 최소 간격이 8.9\~10.5 cm로, 기본 이격 10 cm 경계에 붙어 지나갔다. 그래서 팔 높이 1\~2 cm 차이에도 비켜 간 정도가 크게 흔들렸다. 이격 구역은 강한 소프트 제약이라, 균일 회피는 지나가는 순간 이격 구역 안쪽으로 조금 들어왔다(최소 간격 기준 평균 0.5 cm, 가장 깊이 들어온 실행에서 1.1 cm).

| 세트 | 날짜 | 비켜 간 거리: 유효질량 회피 | 비켜 간 거리: 균일 회피 | 차이 |
|---|---|---|---|---|
| 1 | 2026-12-11 | 22.7 ± 0.9 cm | 12.0 ± 2.7 cm | +10.7 cm |
| 2 | 2026-12-14 | 24.5 ± 2.5 cm | 14.5 ± 1.2 cm | +10.0 cm |
| 3 | 2026-12-14 | 23.9 ± 3.4 cm | 12.2 ± 1.8 cm | +11.7 cm |

조건:
- 서서 왼팔을 로봇 경로 쪽으로 든 사람 한 명(정지 자세), 같은 장면이다. 세트 1은 2026-12-11, 세트 2·3은 2026-12-14에 실행했다. 사람은 세트마다 다시 섰다.
- 유효질량 회피는 실제 사람 앞에서 실시간 인식으로 실행했고, 이때 인식한 사람 자세를 기록했다. 균일 회피는 그 기록을 실시간 실행에서 받은 순서와 간격대로 다시 넣어 실행했다(세트 1은 2회, 세트 2·3은 1회씩). 재생할 때 작업 공간에는 사람이 없었다.
- 두 방식이 같은 사람 자세를 입력으로 받게 하려는 설계다. 사람이 다시 서면 같은 자세를 취하려 해도 팔 위치가 조금씩 달라져, 그 차이가 두 방식의 차이에 섞이기 때문이다.
- 비켜 간 거리의 기준 경로는 세트마다 그 세트의 사람 없음 실행이다.
- 평균 ± 표준편차는 통과 단위다. 같은 실행의 통과끼리는 서로 독립이 아니다. 처음 통과는 홈에서 출발해 길이 달라 제외했다.

![같은 통과에서 두 방식 비교](media/compare_A.gif)

세트 1의 같은 사람 자세, 같은 통과를 위에서 비스듬히 본 장면이다. 실물 로봇의 관절 기록과 사람 기록을 Isaac Sim에서 다시 그린 것으로, 시뮬레이션 결과가 아니다. 왼쪽 유효질량 회피(주황)는 실제 사람 앞에서 실행한 것이고 오른쪽 균일 회피(파랑)는 그 실행에서 기록한 사람 자세를 재생해 실행한 것이다. 회색 점선은 사람 없이 실행한 경로다. 이 통과에서 유효질량 회피는 22.1 cm 비켜 가며 16.7 cm를 지켰고, 균일 회피는 12.8 cm 비켜 가며 최소 9.3 cm까지 다가갔다.

두 표는 [`set_table.py`](main_pc/goal1/real/analysis/set_table.py)가 손끝 경로 csv에서 다시 낸다(5.3절).

### 1.2 비켜 가는 비용

| | 유효질량 회피 | 균일 회피 | 사람 없음 |
|---|---|---|---|
| 20 s 안의 목표 도착 횟수 | 8 | 11 | 12 |
| 한 통과 시간 (A → B) | 3.54 ± 0.67 s | 2.48 ± 0.09 s | 2.34 ± 0.04 s |

목표 도착 횟수는 통과점, B, A에 닿은 횟수를 모두 센 값이다(A → 통과점 → B → A 한 번에 3회). 세 세트 모든 실행에서 방식마다 같은 횟수였다. 통과 시간은 그중 A에서 B까지만 잰 값이고, B에서 A로 돌아가는 시간은 들어 있지 않다. 세 세트를 합친 통과 단위 평균 ± 표준편차다.

- 유효질량 회피는 더 크게 비켜 가므로 한 통과가 균일 회피보다 약 1.1 s 길었다. 같은 20 s 동안 목표에 닿은 횟수는 11회에서 8회로 줄었다.
- 멈춘 통과는 없다. 세 세트의 열 실행 모두 정상 종료했다.

### 1.3 길이 막혔을 때

![길이 막혔을 때 두 방식이 기다린 자리](media/block_A.gif)

위 칸은 유효질량 회피 실행의 실제 카메라 영상과 인식한 몸이다. 아래 두 칸은 실물 기록(측정 관절, 사람 기록)을 Isaac Sim에서 다시 그린 장면으로, 왼쪽이 유효질량 회피, 오른쪽이 균일 회피다. 선은 왼 아래팔에 가장 가까운 로봇 점이고, 화면의 숫자는 사람이 자리 잡은 뒤 첫 다가가기의 기다린 간격이다.

로봇이 사람 왼 아래팔 쪽으로 곧장 다가가고, 목표점이 팔 바로 앞이라 두 방식 모두 갈 수 없는 장면이다. 사람이 자리 잡은 뒤의 다가가기 3번에서, 유효질량 회피는 왼 아래팔에서 **17.1\~20.0 cm**, 균일 회피는 **12.4\~13.4 cm** 떨어져 기다렸다(MPC 간격). 세 번 모두 유효질량 회피가 더 멀었다. 기다린 자리에서 아래팔 쪽 사람 유효질량은 5.4\~7.2 kg으로 기준값 2 kg보다 컸다. 유효질량 회피는 이 방향의 이격 구역을 넓혀, 부딪혔을 때 힘이 더 크게 걸릴 것으로 예상되는 방향에서 더 멀리서 멈추고 기다렸다. 균일 회피는 유효질량 회피 실행에서 기록한 사람 자세를 재생해, 같은 자세로 실행했다. 같은 기록으로 실행한 SIL에서도 세 번 모두 유효질량 회피가 더 멀리서 기다렸다(왼 아래팔에서 16.9\~21.1 cm 대 12.5\~13.5 cm).

이 절의 숫자는 [`block_table.py`](main_pc/goal1/real/analysis/block_table.py)가 로봇 쪽 csv에서 다시 낸다(5.3절).

### 1.4 실물과 SIL 비교

실물 실행 열두 번을 각각 같은 입력의 SIL과 통과 단위로 견주었다(세 세트의 열 번 + 세트 1과 같은 날 유효질량 회피 2회).

SIL은 실물 MPC 프로그램에서 자동으로 만든 사본을 쓴다. 비용, 사람 입력 처리, 옵션은 실물과 같다. MPC가 한 번 계산하는 동안 시뮬레이션 시간을 멈추므로 계산 시간은 결과에 영향을 주지 않는다. SIL 도구와 실행 기록은 이 저장소에 넣지 않았다.

| | SIL에서 |
|---|---|
| 실물과 같은 것 | MPC 프로그램과 옵션, 장면, 출발 관절, 난수 시드. 사람은 그 실물 실행이 받은 사람 기록을 실물에서 받은 시각에 넘긴다(인식 지연과 잡음이 기록에 들어 있다) |
| 모형으로 둔 것 | 로봇. 명령이 2주기(1주기는 1/60 s, 2주기는 약 33 ms) 뒤 측정에 그대로 나타난다. 실물 기록에서 보낸 명령과 가장 잘 맞는 측정도 열두 실행 모두 2주기 뒤였다 |
| 빠진 것 | 인식 계산, 로봇 동역학, 접촉, 제어 PC 브리지, 실물 쪽에만 있는 발행 옵션(목표와 함께 0.5 s 안의 계획 점 보내기, MPC 주기를 사람 기록 도착에 맞추기, 목표를 주기 시작 + 12 ms에 발행하기) |

| 실물 − SIL | 평균 | 최대 |
|---|---|---|
| 비켜 간 거리 (사람 있는 실행의 두 번째 이후 통과, 실행 끝에 잘린 1통과를 뺀 21통과) | 1.0 cm | 2.6 cm |
| 최소 간격 (21통과) | 0.7 cm | 1.7 cm |
| 통과 단위 손끝 경로 RMSE (처음 통과와 사람 없음 포함, 실물과 SIL 모두 B에 닿은 통과, 42통과) | 2.7 cm | 8.8 cm |
| 20 s 안의 도착 횟수 | 12회 모두 같음 | |

- 두 방식의 차이도 같게 나왔다. 세 세트를 합친 비켜 간 거리 차이(유효질량 − 균일)는 실물 +11.0 cm, SIL +10.9 cm다. 최소 간격 차이는 실물 +8.8 cm, SIL +8.2 cm다.
- 균일 회피가 통과마다 흔들린 것도 SIL이 재현했다(실물 9.2\~16.4 cm, SIL 9.4\~15.8 cm). 실물 로봇 탓이 아니라 경계에 붙어 지나가는 방식 탓이다.
- RMSE 최대 8.8 cm는 균일 회피의 한 통과다. 실물은 그 통과에서 한 번에 휘지 않고 두 번 휘었고 SIL은 한 번에 휘었다. 그 통과의 비켜 간 거리 차이는 1.9 cm다.
- 길이 막힌 장면도 같은 방법으로 SIL에 넣었다. SIL에서도 세 번 모두 유효질량 회피가 더 멀리서 기다렸다. 왼 아래팔에서 실물은 유효질량 17.1\~20.0 cm 대 균일 12.4\~13.4 cm, SIL은 16.9\~21.1 cm 대 12.5\~13.5 cm다([1.3절](#13-길이-막혔을-때)).

남은 차이의 원인 후보:

| 후보 | 확인한 것 | 판단 |
|---|---|---|
| 실물 로봇의 추종 오차 | 보낸 명령 대비 손끝 RMS 0.1\~0.2 cm | 남은 차이보다 한 자릿수 작다 |
| 계산 시간의 흔들림 | 목표를 1/60 s 안에 내보내지 못한 비율이 가장 높은 실행(1.7 %)도 경로 오차가 다른 실행과 같은 수준 | 영향이 보이지 않는다 |
| 명령 지연 모형 | 세트 1 날의 여섯 실행에서, 3주기 모형(지연을 줄이는 설정을 쓰지 않은 실물 기록으로 맞춤)이면 통과 단위 RMSE 5.5 cm, 2주기 모형이면 2.4 cm | 가장 큰 요인이다. SIL은 2주기 모형을 쓴다 |

![통과별 실물 대 SIL](media/sim2real_scatter.png)

점 하나가 통과 하나다(처음 통과와 사람 없음 포함 43점). 가로는 SIL, 세로는 실물이고 점선(y = x)에 가까울수록 같다. 파랑은 균일 회피, 주황은 유효질량 회피, 회색은 사람 없음이거나 실행 끝(20 s)에 잘려 B에 닿지 못한 통과다. 멈춘 통과는 실물과 SIL 모두 없다. 상관계수 r은 회색을 뺀 30점으로 계산했고, 점이 적고 같은 실행의 통과끼리 독립이 아니라 참고값이다.

### 1.5 실시간 동작

- **반응 지연:** 사람이 카메라에 찍힌 순간부터 그 모습을 반영한 명령으로 로봇이 움직이기까지 가운데 값 **72.7 ms**(느린 5 % 경계 80.6 ms)다. 지연을 줄이는 설정(인식 쪽 처리 줄이기, 박자 맞춤, 발행 시각 고정, 브리지 계획 모드)을 쓰지 않은 구성은 같은 방법으로 잰 값이 138 ms 이상이다. 설정 목록, 구간별 표, 재는 방법, 조건은 [docs/LATENCY.md](docs/LATENCY.md)에 있다.
- **마감 초과:** MPC가 목표를 정해진 시간(1/60 s) 안에 내보내지 못한 비율은 세 세트의 열 실행에서 0\~1.7 %다(세트 1: 0.08, 0, 1.67, 0.17 %, 세트 2·3: 1.25, 0.08, 0, 0.17, 1.50, 0 %). 길이 막힌 장면의 두 실행은 0.16 %, 0 %다. 이 설정을 쓰지 않은 실물 실행(실제 사람 앞) 29회의 가운데 값은 3.4 %다.
- **오류와 한계 위반:** 세 세트의 열 실행과 길이 막힌 장면의 두 실행 모두 Franka 오류 0이고 브리지 명령의 속도·가속도·저크 한계 위반은 한 번도 없다. 분석한 실행은 모두 반사 정지 0이다. 그 밖에 로봇 반사 정지로 멈춘 실행이 1회 있었고, 같은 조건으로 다시 실행했다.
- **관절 상태 나이:** MPC가 계산에 쓴 관절 상태가 측정된 지 얼마나 지났는지다(주기 시작과 명령 발행 직전에 잰다). 지연을 줄이는 설정을 쓴 실물 실행 24회(2026-12-03\~12-14) 중 반사 정지로 멈춘 1회를 뺀 23회에서 MPC가 받은 관절 상태의 나이는 최대 4.9 ms였다.

## 2. 시스템 구성

![시스템 구성](media/system_architecture.png)

- **메인 PC:** 사람 인식, 사람 노드, MPC가 GPU 하나를 나눠 쓴다(NVIDIA MPS, 인식 몫 50 %). MPC는 시뮬레이터 화면 없이 NVIDIA GPU MPC 라이브러리로 60 Hz로 실행된다. 사람 데이터와 관절 상태는 각각 별도 프로세스가 받아 공유 메모리에 최신 하나만 둔다.
- **사람 인식:** RGB-D 영상에서 사람 몸을 추정하고 사람 노드가 부위별 캡슐과 질량·관성을 낸다. 공개된 인식 코드는 [hrc_ws-public](https://github.com/ukhyeon/hrc_ws-public)에 있다. 이 실험에 쓴 인식 사본(처리 시간 개선 포함)과 사람 노드는 이 저장소와 공개 저장소에 넣지 않았다. MPC가 받는 형식은 [docs/human_interface.md](docs/human_interface.md)에 있다.
- **제어 PC:** 게이트웨이가 유선 LAN 쪽 ROS 네트워크와 브리지 쪽 localhost 네트워크를 연결한다. 브리지는 MPC가 보낸 0.5 s 계획을 Ruckig로 따라가며 1 kHz 위치 명령을 낸다. 새 계획이 오지 않으면(MPC나 네트워크가 멈춘 경우) 브리지는 바로 서지 않고 두 단계로 선다. 첫째, 마지막 계획을 받고 50 ms가 지나면 목표를 그 계획의 첫 점(속도 0)으로 바꾼다. 첫 점은 계획이 시작하는 시각의 자리라서 로봇은 이미 그 점을 지나 있고, 그쪽으로 되돌아가기 시작한다. 둘째, 마지막 계획을 받고 0.1 s가 지나면 가속도·저크 한계 안에서 감속해 선다. 되돌아가던 움직임도 이때 감속해 끝나므로, 첫 점 근처까지 돌아와 서기도 하고 돌아가는 도중에 서기도 한다. 실물 시험에서 손끝이 약 6 / 8 cm/s로 움직이던 중에 계획을 끊자, 손끝은 최대 3.1 / 4.5 mm 더 간 뒤 되돌아와 섰고, 마지막 계획부터 명령 속도 0까지 155 / 158 ms였다(값은 두 번의 시험 순서). 더 빠른 동작에서는 재지 않았고, 빠를수록 더 간 거리와 되돌아가려는 폭이 커진다([정지 시험](docs/ENGINEERING_NOTES.md)).

## 3. 방법

로봇 충돌 구마다 가장 가까운 사람 부위까지의 간격과 방향을 구한다. 그 방향으로 부딪혔을 때 사람 부위가 받는 질량(사람 쪽 유효질량)이 부위별 기준값보다 클수록 이격 구역이 두껍다. 이격 구역 바깥에는 위험 필드를 두어 경계에 닿기 전부터 비켜 가게 한다. 식과 정의는 [effmass-mpc의 방법 절](https://github.com/ukhyeon/effmass-mpc#2-방법)에 있고 실물에서도 같은 식을 쓴다.

| 기호 | 코드 옵션 | 실물 공식 값 | 뜻 |
|---|---|---|---|
| $d_0$ | `--human-d-base`, `real_run.sh --other-d-base` | 0.10 m | 기본 이격 (팔 / 그 밖의 부위) |
| $k$ | `real_run.sh --method`, `--other-k-gain` | 균일 회피 0, 유효질량 회피 0.10 m | 유효질량에 따른 이격 증가 |
| $\eta_{max}$ | `real_run.sh --eta-max` | 0.25 m | 이격 구역 두께 상한 |
| $m_h$ | `MASS_MODE=human` | human | 사람 쪽 유효질량만 쓴다 |
| $m_{iso}$ | `goal1/data/iso_15066.json`, `--human-shoulder 1` | 위팔 3, 아래팔 2, 손 0.6, 어깨 3 kg | 부위별 기준 유효질량 (ISO/TS 15066:2016, Annex A) |
| $W$ | `--human-field 1 --hf-wt` | 100 | 위험 필드 세기 |
| — | `real_run.sh --speed` | 0.5 m/s | 손끝 속도 목표 |
| — | `--human-robot-exclude` | link0, link1 | 사람 비용에서 제외한 로봇 링크 |

나머지 옵션과 스위치 파일은 [docs/EXPERIMENT_OPTIONS.md](docs/EXPERIMENT_OPTIONS.md)에 있다.

## 4. 요구 사항

하드웨어:
- 1x Franka Research 3 (FCI)
- 1x RGB-D 카메라 (Azure Kinect)
- 2x PC: 메인 PC(사람 인식과 MPC, NVIDIA GPU), 제어 PC(실시간 커널)
- 두 PC를 연결하는 유선 LAN

메인 PC는 Ubuntu 22.04, ROS 2 Humble, RTX 2080 Ti에서 시험했다. 제어 PC는 PREEMPT_RT 커널과 Docker 위의 franka_ros2를 쓴다.

| 의존성 | 비고 |
|---|---|
| effmass-mpc | 공통 코드. 이 저장소의 `main_pc/`를 그 위에 같은 경로로 겹쳐 놓는다 |
| Isaac Sim 4.5의 python, cuRobo (NVIDIA GPU MPC 라이브러리), NVIDIA Warp | 별도 설치. cuRobo는 CUDA 11.8 툴킷으로 빌드한다. 시뮬레이터 화면은 쓰지 않는다 |
| FR3 로봇 설정 (franka_description의 FR3 v2.1 URDF, 충돌 구) | 타사 자산에서 나온 것이라 넣지 않았다. `goal1/fr3v2_1/`에 만든다 |
| ISO/TS 15066 부위별 값 | `goal1/data/iso_15066.json` (형식 예시만 넣었다) |
| hrc_ws (사람 인식) | [hrc_ws-public](https://github.com/ukhyeon/hrc_ws-public). 설치 순서는 그 저장소의 [SETUP.md](https://github.com/ukhyeon/hrc_ws-public/blob/main/SETUP.md)에 있다. 이 실험의 인식 사본과 사람 노드는 공개하지 않았다 |
| 제어 PC: franka_ros2 v2.7.1 (Docker), Ruckig 0.9.2 (`ros-humble-ruckig`) | 실시간 커널. 시험한 판이다 |

## 5. 실행

주소와 사용자 이름은 변수로 적었다: `<CTRL_PC>` 제어 PC 주소, `<CTRL_USER>` 제어 PC 사용자, `<ROBOT_IP>` 로봇 주소. 자세한 설치, 안전과 정지 순서는 [docs/setup_and_run.md](docs/setup_and_run.md)에 있다.

### 5.1 제어 PC

1. 이 저장소의 `control_pc/`를 제어 PC의 `~/franka_ws/`에 놓고, 브리지와 게이트웨이 패키지(`control_pc/src/`)는 컨테이너의 `/ros2_ws/src`인 `~/franka_ws/franka_ros2/`에 놓는다.
   ```bash
   rsync -a --exclude src control_pc/ ~/franka_ws/ && rsync -a control_pc/src/ ~/franka_ws/franka_ros2/
   ```
2. franka_ros2 컨테이너(`franka_ros2`) 안에서 브리지와 게이트웨이를 빌드한다. 계획 모드용 작업공간 빌드는 [control_pc/docs/ENABLE_PLAN.md](control_pc/docs/ENABLE_PLAN.md)를 따른다.
   ```bash
   docker exec franka_ros2 bash -c "cd /ros2_ws && colcon build --packages-select fr3_mpc_bridge c6_gateway"
   ```
3. 로봇 주소를 두 곳에 준다. 홈 자세 이동은 franka_bringup 설정 파일의 `robot_ip`를, 실시간 연결은 `ROBOT_IP`를 읽는다. 그다음 tmux 세션 "franka"를 열어 둔다. 실행은 메인 PC가 이 세션에 명령을 입력해 진행한다.
   ```bash
   sed -i 's/^  robot_ip: .*/  robot_ip: "<ROBOT_IP>"/' ~/franka_ws/franka_ros2/franka_bringup/config/franka.config.yaml
   export ROBOT_IP=<ROBOT_IP>; tmux new -s franka
   ```

### 5.2 메인 PC

명령은 `~/effmass_mpc`에서 실행한다.

1. [effmass-mpc](https://github.com/ukhyeon/effmass-mpc)를 `~/effmass_mpc`에 받고 이 저장소의 `main_pc/`를 겹쳐 놓는다. 다른 위치면 `EFFMASS_ROOT`를 준다.
   ```bash
   rsync -a main_pc/ ~/effmass_mpc/
   ```
2. 메시지와 로봇 패키지를 빌드한다.
   ```bash
   cd ~/effmass_mpc/ws && colcon build --packages-select effmass_msgs effmass_robot
   ```
3. 설정 예시 세 개를 복사해 채운다. `hosts.env`에는 `CONTROL_PC=<CTRL_USER>@<CTRL_PC>`와 사람 인식 시작 명령, `fastdds_main_pc.xml`에는 두 PC 주소, `h1_choice.env`에는 실행 설정이 들어간다.
   ```bash
   cd goal1/config && cp hosts.env.example hosts.env && cp fastdds_main_pc.xml.example fastdds_main_pc.xml && cp h1_choice.env.example h1_choice.env
   ```
4. 사람 쪽을 켠다. 사람 데이터가 15 Hz 이상 오면 정상이다.
   ```bash
   goal1/real/rp5_human_up.sh start
   ```
5. 실물을 실행한다. 제어 PC의 홈 자세와 브리지를 켜고 사람 데이터와 GPU를 확인한 뒤 MPC를 20 s 실행하고 정지 순서까지 마친다. 결과는 `goal1/runs/<이름>_*`에 남는다.
   ```bash
   goal1/scripts/real_run.sh goal1/real/scenes/scene_main_1.json 20 --human --method effmass --eta-max 0.25 \
     --other-d-base 0.10 --other-k-gain 0.10 --pose none --speed 0.5 --smooth --e2e --plan-pub --leg-timeout 15 --trial 1
   ```
   균일 회피는 `--method uniform --other-k-gain 0`이다. 같은 사람 기록으로 비교하려면 `--human` 대신 `--human-replay <유효질량 실행>_human.npz`를 쓴다. 길이 막힌 장면은 장면 파일, 실행 시간, 프로파일이 다르다([docs/EXPERIMENT_OPTIONS.md](docs/EXPERIMENT_OPTIONS.md) 5절).
6. 사람 쪽을 끈다.
   ```bash
   goal1/real/rp5_human_up.sh stop
   ```

### 5.3 표 다시 내기

1.1\~1.3절의 숫자를 로봇 쪽 csv에서 다시 낸다. CPU만 쓰고 numpy만 있으면 된다.

```bash
cd main_pc/goal1/real/analysis && python3 set_table.py && python3 block_table.py
```

정상이면 `set_table.py`가 세트별 표와 합친 표를 내고, 그 마지막 줄은 `all sets, effmass - uniform: detour +11.0 cm, min gap +8.8 cm`다. `block_table.py`는 다가가기별 기다린 간격과 `effmass waiting gap 17.1-20.0 cm, uniform 12.4-13.4 cm, effmass farther at every approach: True`를 낸다.

영상은 실행 기록(측정 관절, 사람 기록, 계획 경로)과 실행 중 저장한 카메라 영상을 Isaac Sim으로 다시 그려 만들었다. 그리는 도구는 이 저장소에 넣지 않았다.

## 6. 저장소 구조

```
main_pc/goal1/scripts/          MPC(rp2_mpc_rt.py), 유효질량 비용 커널(g1_meff_gpu.py), 실물 실행(real_run.sh), 사람 입력 거르기
main_pc/goal1/real/             사람 쪽 켜기·끄기, 인식 시작, 합성 사람
main_pc/goal1/real/replay/      사람 기록 재생
main_pc/goal1/real/scenes/      장면 파일과 장면 도구
main_pc/goal1/real/switches/    MPC·브리지 스위치 파일 (공식 설정)
main_pc/goal1/real/analysis/    표 다시 내기(set_table.py, block_table.py), 로봇 쪽 csv(data/), 실행 기록 분석
main_pc/goal1/config/           프로파일, 받침 제외 구역, 설정 예시
main_pc/goal1/data/             사람 형상, 기준 유효질량 덮어쓰기와 형식 예시
main_pc/ws/src/                 사람 데이터 메시지(effmass_msgs), FR3 충돌 구별 역관성(effmass_robot)
control_pc/run/                 제어 PC 실행·정지 순서(run_real_step3.sh), 실행 뒤 분석
control_pc/run_fake/            로봇 없이 가짜 하드웨어 리허설
control_pc/src/                 브리지(fr3_mpc_bridge), 게이트웨이(c6_gateway)
control_pc/switches/            브리지 계획 모드 설정
control_pc/latency/             반응 지연의 제어 PC 구간 분석
control_pc/docs/                제어 PC 안내, 브리지 따라 읽기, 켜고 되돌리는 법
docs/                           반응 지연, 실험 옵션, 코드 지도, 사람 입력 형식, 설치·실행, 정지 시험
media/                          GIF, 그림
```

`goal1/` 아래 폴더 이름과 파일 이름 앞부분(`rp2_`, `rp5_`, `g1_`)은 개발 단계 이름을 그대로 둔 것이다. 파일마다 역할은 [docs/CODE_MAP.md](docs/CODE_MAP.md)에 있다.

## 7. 한계

1. 사람은 한 명이다. 지나가는 데모(1.1절)는 자세 하나, 장면 하나다. 길이 막힌 장면은 두 방식을 한 번씩 실행했다.
2. 실제 사람 앞에서 실시간 인식으로 실행한 것은 두 장면 모두 유효질량 회피뿐이다. 균일 회피는 그 기록을 재생했다. 그래서 인식 지연과 실시간 잡음은 유효질량 회피 쪽에만 있다. 재생은 기록 시각을 다시 찍어, MPC가 쓴 사람 정보의 나이가 실시간보다 약 7 ms 젊다.
3. SIL에는 인식 계산, 로봇 동역학, 접촉이 없다. 사람은 기록으로 넣었다.
4. 같은 출발 관절에서도 실물과 SIL의 손끝이 0.4\~1.0 s 안에 1 cm 벌어진다. 원인은 확인하지 않았다. 측정 상태의 작은 차이가 매번 MPC 계산에 들어가는 되먹임으로 보인다.
5. 회피 거리와 이동 시간 사이의 균형을 정하는 정량 기준을 정하지 않았다. 유효질량 회피는 균일 회피보다 약 11 cm 더 비켜 갔지만, 20초 안 도착 횟수는 11회에서 8회로 줄었다. 거리 이득이 어느 정도일 때 시간 손실을 감수할 만한지 정한 기준이 없다. 그래서 이격 구역과 위험 필드의 설정 값을 이 균형에 맞춰 최적화하지 않았다.
6. 움직이는 중에 계획이 끊기면 로봇은 바로 서지 않고, 지나온 쪽으로 조금 되돌아간 뒤 선다(2절). 끊긴 뒤에는 새 사람 정보가 없으므로, 이 되돌아가는 움직임은 사람의 새 자세를 보지 않고 이루어진다. 동작을 바꾸면 바꾼 동작을 실물에서 다시 시험해야 하는데, 실물 실험이 끝나 그럴 수 없어 지금 동작을 그대로 두었다. 시험과 숫자는 [docs/ENGINEERING_NOTES.md](docs/ENGINEERING_NOTES.md)에 있다.

## 8. 앞으로 할 일

- **두꺼운 균일 회피와 비교:** 이번 비교의 균일 회피는 이격 0.10 m 한 가지다. 그래서 비켜 간 거리 차이에는 방향별 유효질량의 효과와 이격 구역이 두꺼워진 효과가 섞여 있다. 이격을 고르게 두껍게 한 균일 회피와 비교해 둘을 나눈다.
- **움직이는 사람:** 움직이는 사람 앞에서 정량 평가를 한다. 지금 MPC는 사람이 지금 속도 그대로 움직인다고 예측한다. SMPL 기반 동작 예측을 넣어 비교한다.

## 9. 관련 저장소와 참고문헌

- [effmass-mpc](https://github.com/ukhyeon/effmass-mpc): 방법과 시뮬레이션 비교(메인 데모, 멈춤 데모)
- [human-robot-safety-system](https://github.com/ukhyeon/human-robot-safety-system): 석사 연구. SMPL 기반 개인별·방향별 사람 유효질량을 실시간으로 추정해 충돌 위험 평가와 속도 조절에 적용했다.
- [hrc_ws-public](https://github.com/ukhyeon/hrc_ws-public): 사람 인식(공개판)
- [franka-depth-mppi](https://github.com/ukhyeon/franka-depth-mppi): Isaac Sim Franka의 MPPI에 손 근접 비용을 더한 이전 프로젝트

1. ISO/TS 15066:2016, Robots and robotic devices - Collaborative robots.
2. G. Williams et al., "Information theoretic MPC for model-based reinforcement learning," ICRA, 2017.
3. B. Sundaralingam et al., "cuRobo: Parallelized collision-free minimum-jerk robot motion generation," arXiv:2310.17274, 2023.
4. L. Berscheid and T. Kröger, "Jerk-limited real-time trajectory generation with arbitrary target states," RSS, 2021. (Ruckig)
5. M. Loper et al., "SMPL: A skinned multi-person linear model," ACM Trans. Graphics, vol. 34, no. 6, 2015.
