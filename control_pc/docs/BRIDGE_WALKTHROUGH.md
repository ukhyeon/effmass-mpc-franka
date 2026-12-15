# fr3_mpc_bridge 코드 안내서 (위치 방식, 지금 추종기)

작성 2026-11-19. 읽는 사람: C++와 ROS 2는 알지만 이 코드는 처음 보는 사람.

## 0. 읽기 전에: 어느 파일, 어느 줄 번호인가

- 줄 번호는 **Ruckig 작업 직전 사본** 기준이다:
  `~/franka_ws/controller_dev/ruckig/backup_before_ruckig/` (2026-11-19 19:17에 저장됨)
  - `src/mpc_target_controller.cpp` (564줄). 아래에서 `cpp:줄`로 적는다.
  - `include/fr3_mpc_bridge/position_interpolator.hpp` (150줄). 아래에서 `interp:줄`로 적는다.
  - `include/fr3_mpc_bridge/mpc_target_controller.hpp` (135줄). 아래에서 `hpp:줄`로 적는다.
- 작업 중인 원본(`~/franka_ws/franka_ros2/fr3_mpc_bridge/`)은 다른 세션이 Ruckig 옵션을 넣는 중이다. 그래서 줄 번호가 다르다(cpp 641줄).
  `trajectory_generator: current`(기본)일 때 동작은 이 안내서와 같아야 한다. Ruckig 작업이 끝나면 줄 번호를 원본 기준으로 다시 맞춘다.
- 이 안내서는 `command_mode: position`만 다룬다. 토크 방식(`computeTorque`, `cpp:198-223`)은 다루지 않는다.

## 1. 큰 그림

```
MPC (메인 PC, 약 60 Hz)
   │  std_msgs/Float64MultiArray, 관절 각도 7개
   ▼
~/target 구독 콜백 (실시간 아님, executor 스레드)        cpp:298-318
   │  검사 → Target{q, seq} → RealtimeBuffer.writeFromNonRT()
   ▼
update() (실시간 1 kHz 스레드, controller_manager가 부름)   cpp:70-108
   │  ① dt 재기 → ② 기준 만들기 + 추종기 → ③ 끊김 처리 → ④ 안전 처리 → 위치 명령 적기
   ▼
<joint>/position 명령 인터페이스 → franka_hardware → libfranka → FR3 내부 관절 임피던스 제어기
```

### 1.1 controller_manager가 무엇을 언제 부르는가

| 시점 | 함수 | 하는 일 | 근거 |
|---|---|---|---|
| 불러올 때(load) | `on_init()` | 파라미터 선언만 한다. 기본값 `command_mode: torque`, `use_robot_time: true`, `position_*` | `cpp:323-354` |
| configure | `on_configure()` | 파라미터를 읽고 검사한다. 범위 밖이면 FAILURE. `~/target` 구독과 `~/debug` 발행자를 만든다 | `cpp:375-503` |
| configure 직후 | `command_interface_configuration()`, `state_interface_configuration()` | 위치 방식이면 명령은 `<joint>/position` 7개. 상태는 position·velocity 14개 + `robot_time` 1개 | `cpp:39-65` |
| activate | `on_activate()` | 지금 각도로 모든 상태를 초기화한다(아래 3.3절) | `cpp:505-533` |
| 매 1 ms | `update()` | 아래 2절의 네 칸 | `cpp:70-108` |
| deactivate | `on_deactivate()` | 위치 명령은 마지막 값을 그대로 둔다. 보호 장치 횟수와 한계 대비 비율을 로그로 남긴다 | `cpp:535-558` |

`command_mode`는 configure에서 정해진다(`cpp:433-442`). 인터페이스 이름도 여기에 따라 달라진다(`cpp:43`). 그래서 방식을 바꾸려면 다시 configure해야 한다.

### 1.2 목표 콜백과 update()가 값을 주고받는 방법

- 통로는 `realtime_tools::RealtimeBuffer<Target>` 하나다(`hpp:99`).
  `Target`은 `std::array<double,7>`과 순서 번호 `seq`로 된 고정 크기 구조체다(`hpp:34-37`). 복사할 때 메모리를 할당하지 않는다.
- 콜백(`cpp:298-318`)은 실시간 스레드가 아니다. 길이와 NaN을 검사하고, `seq`를 하나 올려 `writeFromNonRT()`로 넣는다.
- update()는 `readFromRT()`로 읽는다(`cpp:130`). 이 함수는 잠금을 `try_lock`으로 시도한다. 콜백이 쓰는 중이라 잠금을 못 얻으면 **기다리지 않고** 직전에 넘겨받은 값을 쓴다. 그래서 실시간 루프가 콜백 때문에 막히지 않는다.
- "새 목표인가"는 값이 아니라 `seq`로 판단한다(`cpp:131`). 같은 각도가 두 번 와도 새 목표로 센다. 반대로 한 번 받은 목표를 두 번 쓰지 않는다.
- 최신 값 하나만 의미가 있으므로 구독 QoS는 깊이 1, best_effort다(`cpp:476-478`). reliable과 best_effort 어느 쪽 발행자와도 연결된다.
- debug 발행도 실시간 루프를 막지 않는다. `RealtimePublisher::trylock()`이 실패하면 그 주기는 건너뛴다(`cpp:258-260`). 메시지 배열은 configure에서 미리 82칸으로 잡아 둔다(`cpp:486`).

## 2. update() 한 번에 하는 일 (네 칸)

update() 본체(`cpp:70-108`)의 순서: dt 재기 → `readState()` → `updateReference(dt)` → `computePosition(dt)` → `writeCommand()` → `publishDebug()`.

### 칸 1. 시간 재기 (dt)

| 항목 | 내용 |
|---|---|
| 위치 | `cpp:72-91`, robot_time 상태 인터페이스 요청 `cpp:59-63`, 고정 주기 계산 `cpp:463-466`, 켤 때 초기화 `cpp:529` |
| 파라미터 | `use_robot_time` (기본 true), controller_manager의 `update_rate` (1000) |

- `use_robot_time: true` (실제 로봇): 상태 인터페이스 `<robot>/robot_time`(`state_interfaces_[14]`)의 차이를 dt로 쓴다(`cpp:79-83`). 켠 뒤 첫 주기는 아직 이전 값이 없으므로 고정 주기를 쓴다.
  주기를 하나 놓치면 dt가 2 ms가 되고 명령도 그만큼 앞으로 간다. 공식 `joint_position_example_controller`와 같은 방식이다(`franka_example_controllers/src/fr3/joint_position_example_controller.cpp:63-71`).
- `use_robot_time: false` (가짜 하드웨어, Gazebo): `robot_time`이 없으므로 고정 주기 `1 / update_rate`를 쓴다(`cpp:84-86`).
- 보호: dt가 0 이하이거나 10 ms를 넘으면 1 ms로 본다(`cpp:88-90`).
- **컴퓨터 시계로 생긴 문제와 고친 곳.** 처음에는 controller_manager가 넘겨 주는 `period`(컴퓨터 시계)로 적분했다. 이 값은 ±15 µs쯤 흔들린다.
  - FCI는 명령이 정확히 1 ms 간격이라고 보고, 연속한 명령을 차분해 속도·가속도·저크를 검사한다.
  - 명령 각도는 같은 곡선 위에 있어도, 흔들리는 dt로 적분한 값을 1 ms 격자로 다시 차분하면 그 흔들림이 저크로 커진다. 이렇게 사양 한계 위반이 생겼다.
  - 기록에 남은 수치는 가속도 21 rad/s², 저크 37,458 rad/s³(사양 10, 5000)이다(`~/franka_ws/NOTES_controller.md:203-204`).
  - 237번은 이전 보고의 숫자로, 파일에서 확인되지 않음.
    (찾아본 곳: `controller_dev/results/`, `controller_dev/pos_mode/`, `controller_dev/jtc/results/`의 로그·json·md, 시제품 단계 실행 `_mpc_results/P_smoke*/launch.log`.
    P_smoke는 이미 고정 주기(`use_robot_time: false`)로 고친 뒤의 실행이라 위반 0/0/0이다.)
  - 고친 곳: `cpp:73-87` (robot_time 또는 고정 주기), `cpp:59-63` (robot_time 상태 인터페이스 요청), `cpp:463-466` (`fixed_period_`).
- 토크 방식은 지금도 `period`를 그대로 쓴다(`cpp:72`). 토크 방식은 dt로 위치 명령을 적분해 보내지 않으므로, 이 문제가 생기지 않는다.

### 칸 2. 궤적 만들기

두 단계다. (가) 60 Hz 목표를 이어 **기준** r(t), rv(t)를 만들고, (나) 저크 제한 추종기가 그 기준을 따라가며 1 ms 명령을 만든다.

**(가) 기준 만들기: `updateReference()` `cpp:128-190`**

| 항목 | 내용 |
|---|---|
| 파라미터 | `target_period` (1/60 s), `position_limit_margin` (0.1 rad), `ref_velocity_filter_alpha` (1.0 = 필터 없음) |

- 새 목표가 오면(`cpp:131-148`) 구간을 새로 잡는다.
  - 구간 시작 `seg_start_` = **지금 기준 각도 `q_ref_`**. 직전 목표가 아니다.
  - 구간 끝 `seg_goal_` = 최신 목표(관절 한계 안으로 자른 값).
  - 그래서 직전 구간을 다 가지 못했어도 기준이 튀지 않는다. 지금 있는 곳에서 새 목표로 방향을 바꾼다.
- 구간 안에서는 `s = min(1, 경과시간 / target_period)`로 직선 보간한다(`cpp:169-173`, `cpp:180`). 다음 목표가 늦으면 s=1에서 구간 끝에 머문다.
- 기준 속도 `dq_ref_` = 이번 주기에 기준이 움직인 양 / dt(`cpp:187`)다. 구간 안에서는 (goal − start)/target_period로 일정하고, 구간이 바뀌는 순간 계단처럼 바뀐다.
- 토크 방식의 기준 속도 상한 `max_ref_velocity`는 위치 방식에서 쓰지 않는다(`cpp:181-183`). 한계는 (나)의 추종기가 지킨다.
- 이 구조 때문에 지연이 생긴다. 목표가 도착한 뒤 1/60 s에 걸쳐 그 값에 닿으므로, 원래 목표보다 약 16 ms 늦다.
  MPC 기록 재생에서 잰 잇는 지연은 15\~16 ms였다. 이 가운데 추종기 몫은 0\~1 ms다(`NOTES_controller.md:215`).

**(나) 저크 제한 추종기: `JerkLimitedTracker::step()` `interp:68-92`, 호출 `cpp:228-231`**

| 항목 | 내용 |
|---|---|
| 파라미터 | `position_kp` 20, `position_kv` 60, `position_ka` 200 (1/s), `position_velocity_scale` 0.9, `position_max_acceleration` (A) 8 rad/s², `position_max_jerk` (J) 4000 rad/s³ |
| 켤 때 검사 | kp·kv·ka > 0, ka·0.001 < 1, 0 < scale ≤ 1, A ≤ 10, J ≤ 5000 (`cpp:450-461`) |

관절마다 1 ms에 아래 순서로 자른다. p, v, a는 추종기의 명령 위치·속도·가속도다(측정값이 아니다).

1. **이 자세의 속도 한계** `vu`, `vl` = libfranka 자세별 속도 한계 × `velocity_scale`(`interp:73-74`). 0.9를 곱하는 곳이 여기다.
   자세별 한계 식은 libfranka 0.20.4 `rate_limiting.h`의 `computeUpper/LowerLimitsJointVelocity`를 옮긴 것이다(`interp:32-46`). 관절이 한계 각도에 가까워질수록 0으로 줄어든다.
2. **원하는 속도** `vd = rv + sign(e)·min(kp|e|, √(A|e|))`, e = r − p(`interp:76-79`).
   오차가 작으면 비례(kp)이고, 크면 √(A|e|)로 줄인다. √(A|e|)는 가속도 A로 멈출 수 있는 속도다. 멀리 떨어진 목표로 갈 때 넘어가지 않게 하려는 것이다.
3. `vd`를 [vl, vu]로 자른다(`interp:80`).
4. **원하는 가속도** `ad = sign(ev)·min(kv|ev|, √(J|ev|))`, ev = vd − v(`interp:82`). 그다음 ±A로 자른다(`interp:83`).
5. **속도 한계 앞에서 미리 줄이기** `|ad| ≤ √(2J(vu − v))`(`interp:84-86`).
   저크 J로 가속도를 0까지 줄이는 동안 속도가 a²/(2J)만큼 더 오른다. 그만큼 미리 줄여서 속도 한계를 넘지 않게 한다.
6. **저크** `j = clamp(ka·(ad − a), ±J)`(`interp:87`).
7. **적분**: 한 주기 동안 저크가 일정하다고 보고 p, v, a를 정확히 적분한다(`interp:88-90`). 그래서 명령의 속도는 연속이고, 가속도는 한 주기에 J·dt 넘게 바뀌지 않는다.

**가속도 비율이 늘 0.80으로 나온 이유**

- 가속도 한계는 사양 10 rad/s²가 아니라 파라미터 `position_max_acceleration` = 8이다(`cpp:347`, `interp:53`). 4번 단계에서 ad를 ±8로 자른다.
- `a_new = a + ka·dt·(ad − a)`이고 ka·dt = 0.2 < 1이다. 그래서 a는 ad를 넘어가지 않고 다가가기만 한다. 결국 가속도가 큰 구간에서는 |a|가 정확히 8에 붙는다.
- 감시기(`LimitMonitor`, `interp:103-147`)는 명령을 1 ms 후방 차분해 사양 10과 비교한다. 그래서 8/10 = 0.80이 나온다.
- MPC 기록은 모두 8을 넘는 가속도를 요구하는 구간이 있었다(기록 최대 11.6 rad/s², `NOTES_controller.md:217`). 시작할 때 따라잡는 구간도 있다. 그래서 모든 기록·조건에서 0.80이었다.
- 같은 이유로 저크 비율 0.52(≈ 실제 저크 2,600/5000)는 J=4000에 닿지 않은 값이다. 속도 비율은 기본 조건 0.69, 끊김 뒤 다시 따라잡을 때 0.93이었다.
  0.93이 0.9보다 큰 까닭: 추종기는 이번 주기 시작 자세 p의 한계로 자르고, 감시기는 새 자세의 한계로 나눈다. 관절 한계 쪽으로 가면 한계가 줄어든다(`NOTES_controller.md:214`).

### 칸 3. 끊김 처리

| 항목 | 내용 |
|---|---|
| 위치 | `cpp:149-166` (판단, 멈춤 상태), `interp:76-79` (stop일 때 vd = 0), `cpp:131-148` (다시 이어 가기) |
| 파라미터 | `target_timeout` (0.1 s) |

- **판단**: 새 목표가 없는 주기마다 `time_since_target_ += dt`(`cpp:150`)를 한다. 0.1 s를 넘으면 `holding_ = true`, `timeout_events`를 하나 올린다(`cpp:154-159`).
  dt를 쌓으므로 시간 기준은 칸 1과 같다(실제 로봇은 robot_time). 켠 뒤 목표를 한 번도 받지 않았으면(`have_target_ = false`) 이 판단을 하지 않는다. 켤 때부터 이미 holding이기 때문이다.
  2초 끊김 시험에서는 끊긴 뒤 0.084 s에 멈춤 상태가 됐다(0.1 s − 마지막 목표 간격 16 ms).
- **멈춤 중 감속**: `computePosition()`이 `tracker_.step(..., holding_, dt)`를 부른다(`cpp:229`). stop이면 기준을 무시하고 `vd = 0`으로 둔다(`interp:75-79`).
  4\~7번 단계는 그대로 돈다. 그래서 가속도 A, 저크 J 한계 안에서 속도를 줄인다. 바로 서지 않으므로 조금 더 간다. 시험에서는 끊긴 뒤 0.10\~0.17 s에 속도가 0이 됐다.
- **멈춤 중 기준**: 위치 방식에서는 매 주기 `q_ref_`, `seg_start_`, `seg_goal_`를 추종기 위치(지금 명령)에 붙여 둔다(`cpp:162-166`). 기준 속도도 0이 된다(`cpp:180-187`, step = 0).
- **다시 이어 가기**: 새 목표가 오면 `holding_ = false`가 되고, 구간 시작 = `q_ref_` = 지금 명령 위치다(`cpp:141`, `cpp:148`).
  감속하며 더 간 자리에서 새 구간을 시작하므로, 끊기기 전 기준 자리로 뒤로 끌려가지 않는다. 추종기 상태(p, v, a)는 그대로 이어지므로 명령도 연속이다.
- **계획 모드(공식 설정)는 다르다**: 이 칸은 목표만 받는 경우다. 계획을 받는 공식 설정에서는 마지막 계획을 받은 뒤 50 ms에 목표가 그 계획의 첫 점(속도 0)으로 바뀐다(`ruckig_generator.hpp` `stepPlan`). 로봇은 이미 그 점을 지나 있어 그쪽으로 조금 되돌아간 뒤, 0.1 s에 멈춤 상태가 되어 감속해 선다.

### 칸 4. 안전 처리

| 항목 | 위치 | 하는 일 |
|---|---|---|
| 개수가 틀린 목표 | `cpp:299-305` | 7개가 아니면 버리고 `rejected_msgs_`를 올린다. 경고는 1초에 한 번만 찍는다(콜백 스레드라 찍어도 된다) |
| NaN·inf 목표 | `cpp:307-313` | 하나라도 있으면 메시지 전체를 버린다 |
| NaN 상태 | `cpp:111-123`, `cpp:94-98` | `bad_state`를 올리고 그 주기는 계산하지 않는다. 위치 방식에서는 지난 명령을 다시 적는다(아래 주의 참고) |
| 관절 한계 자르기 | `cpp:139-140`, 한계 계산 `cpp:408-412` | 목표를 [사양 q_min + margin, 사양 q_max − margin]으로 자른다. margin = `position_limit_margin` 0.1 rad. 잘리면 `position_limit`을 올린다 |
| 한계 근처 속도 | `interp:35-46`, `interp:73-74` | 자세별 속도 한계가 관절 한계에 가까울수록 0으로 줄어든다 |
| 파라미터 검사 | `cpp:450-461`, `cpp:468-472` | 사양보다 큰 A, J, scale이나 불안정한 ka는 configure에서 거부한다 |
| 켤 때 | `cpp:505-533` | 상태가 NaN이면 켜기를 거부한다. 기준·구간·추종기를 모두 지금 측정 각도로 두고 속도·가속도는 0으로 둔다. 켜기 전에 받은 목표는 `last_seq_`로 무시한다(`cpp:521`). 첫 명령 = 지금 각도다 |
| 비활성화 | `cpp:535-558` | 위치 방식에서는 명령 인터페이스에 아무것도 적지 않는다. 0을 적으면 "관절 0 rad로 가라"는 뜻이 되기 때문이다. 카운터와 한계 대비 최대 비율을 로그로 남긴다 |
| 한계 감시 | `interp:103-147`, `cpp:230` | 1 ms 명령을 후방 차분해 사양(자세별 속도, 가속도 10, 저크 5000)과 비교한다. 넘은 주기 수와 최대 비율을 debug [76-81]에 낸다. 감시만 하고 명령을 바꾸지는 않는다 |

**코드를 읽다 본 점 (고치지 않았다):**
- 상태가 NaN인 주기에는 추종기가 한 주기 멈추고 같은 위치 명령이 다시 나간다(`cpp:94-98`). 움직이는 중이면 그 주기의 명령 속도가 0으로 꺾이므로 FCI 가속도 검사에 걸릴 수 있다.
  실제 로봇에서 상태가 NaN일 가능성은 낮다. 다만 "지난 토크 유지"라는 주석(`cpp:95`)은 토크 방식 기준이다.
- debug 토픽을 1 kHz로 내는 것이 기본이다(`debug_publish_every_n: 1`). 실시간 루프는 trylock만 하므로 막히지 않는다. 대신 발행 스레드와 bag이 1 kHz 메시지를 처리해야 한다.

## 3. 면접에서 나올 만한 질문 5개

**Q1. 60 Hz 목표를 1 kHz 루프에서 같은 값으로 그냥 보내면 왜 안 되나?**
FCI는 1 ms 명령을 차분해 속도·가속도·저크 한계를 검사한다. 16 ms마다 값이 튀면 그 1 ms 안에서 속도가 수십 rad/s가 되어 reflex로 멈춘다.
이 코드는 먼저 1/60 s 직선으로 이어 기준을 만든다(`cpp:169-187`). 그다음 저크 제한 추종기가 p, v, a를 저크 일정 가정으로 적분한다(`interp:87-90`). 그래서 명령의 속도·가속도가 연속이다.
MPC 기록 24개 × 조건 5개(가짜 하드웨어)에서 사양 위반 주기는 0번이었다.

**Q2. dt를 왜 controller_manager의 period로 쓰지 않나?**
period는 컴퓨터 시계라 ±15 µs 흔들린다. FCI는 1 ms 격자로 차분하므로 그 흔들림이 저크로 커진다. 기록된 값은 가속도 21, 저크 37,458 rad/s³였다.
실제 로봇은 `robot_time` 차이를, 시뮬레이션은 고정 1/update_rate를 쓴다(`cpp:73-87`). 공식 joint_position 예제와 같은 방식이다.

**Q3. 토픽 콜백이 실시간 루프를 막지 않게 어떻게 했나?**
- 콜백과 update()는 `RealtimeBuffer`로만 주고받는다. update() 쪽 `readFromRT()`는 try_lock이라 기다리지 않는다(`cpp:130`).
- 넘기는 값은 고정 크기 구조체다(`hpp:34-37`). update()에서는 할당, 출력, 잠금 대기를 하지 않는다.
- debug는 `RealtimePublisher::trylock`이 실패하면 건너뛰고(`cpp:258`), 배열은 configure에서 미리 할당한다(`cpp:486`).
- 경고 로그는 콜백 쪽에서만 찍는다.

**Q4. MPC가 멈추면 로봇은 어떻게 되나?**
- 0.1 s 동안 목표가 없으면 멈춤 상태가 된다(`cpp:154-159`). 추종기 목표 속도가 0이 되어, 가속도 8·저크 4000 한계 안에서 감속한다(`interp:75-79`). 시험에서는 끊긴 뒤 0.10\~0.17 s에 정지했다.
- 멈춘 동안 기준을 명령 위치에 붙여 둔다(`cpp:162-166`). 다시 목표가 오면 그 자리에서 이어 가므로 뒤로 끌려가지 않는다.
- 위 두 줄은 목표만 받는 경우다. 계획 모드(공식 설정)에서는 로봇이 마지막 계획의 첫 점 쪽으로 조금 되돌아간 뒤 선다(칸 3 끝). 실물 시험(움직이는 중 두 곳에서 끊음, 1회씩)에서 마지막 계획부터 명령 속도 0까지 155 / 158 ms였다.
- 0.1 s는 MPC 주기(16.7 ms)의 6배다. 메시지 몇 개가 빠져도 멈추지 않을 만큼의 여유다(빠짐 20% 조건에서 멈춤 없음).

**Q5. 지연이 15\~16 ms인데 어디서 오고, 어떻게 줄이나?**
대부분 기준 만들기에서 온다. 새 목표에 1/60 s에 걸쳐 닿게 직선으로 잇기 때문이다(`cpp:172`). 추종기 몫은 0\~1 ms다.
줄이는 방법은 세 가지다.
- MPC가 내는 목표 속도나 다음 예측 점을 함께 보내, 도착 시점이 아니라 그 시각의 값으로 잇는다.
- 지연을 알고 목표를 앞당겨 보낸다.
- 목표 위치와 속도를 함께 맞추는 생성기(Ruckig)를 쓴다. 아래 4절에 나중에 채운다.
줄이는 대가로 목표 잡음과 튐에 더 민감해진다.

## 4. Ruckig 으로 바뀌는 부분

> (비워 둠) 다른 세션의 Ruckig 옵션(`trajectory_generator: ruckig`) 작업이 끝난 뒤 채운다.
> 채울 항목: 바뀌는 칸(칸 2 (나), 칸 3 감속 방식), 새 파라미터, 목표 속도를 얻는 방법, 지연·한계 비율 비교, 원본 파일 기준 줄 번호.

## 5. 참고 문서

- 설계와 측정: `~/franka_ws/NOTES_controller.md` 9절(위치 방식), `~/franka_ws/DECISIONS.md`
- MPC 기록 재생 결과: `~/franka_ws/controller_dev/results/table_mpc_replay_20261119.md`
- FR3 한계 출처: `~/franka_ws/controller_dev/fr3_limits_source.md`
- 실제 로봇 공식 예제 실행 기록: `~/franka_ws/controller_dev/real_examples_20261119.md`
