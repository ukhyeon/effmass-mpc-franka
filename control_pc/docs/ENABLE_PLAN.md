# 실물 ⑤ 에 계획 모드(night1202 후보) 켜기 · 끄기 · 되돌리기 (제어 PC, 2026-12-02 밤, 실행하지 않음)

지금 설치된 `run/run_real_step3.sh` 는 night1130 e2e echo 판이다(md5 `d30526b22589541ab3c735e165174c8a`).
이 판에 night1202 계획 모드를 합친 사본을 만들어 두었다. 실행 중인 원본은 바꾸지 않았다(아래 "켜기"를 실행해야 바뀐다).

| 파일 | 뜻 |
|---|---|
| `night1202/run_real_step3.plan_e2e.sh` | 설치본 + 계획 모드 스위치. md5 `596daaba06d4d46d5e93e1a768079dd2`. 차이는 `run_real_step3.plan_e2e.diff` (36줄) |
| `night1202/run_real_step3.installed_d30526b2.sh` | 지금 설치본 사본(되돌리기용, md5 `d30526b2…`) |
| `switches/BRIDGE_PLAN_ON` | 스위치 파일. 있을 때만 ⑤ 에서 계획 모드가 켜진다. 지금은 **없다**. |
| `~/franka_ws/franka_ros2/_plan_ws/install` | 브리지·게이트웨이 사본 overlay. 스위치가 있을 때만 source 한다. |

## 스위치가 없을 때 = 지금 설치본과 같음
- 계획 출력(실행 없이 인자만 준 것)을 설치본과 바이트까지 비교했고 모두 같았다.
  - 인자 없음, `--duration 60`, `--session x --fake`, `--bridge-smooth --vel-scale 0.85`, `--e2e-echo`
  - 각각 142, 142, 142, 148, 143줄이다.
- 실행 경로도 같다. 스위치가 없으면 `GW_BIN` 은 원래 `/ros2_ws/install/.../c6_gateway_node` 이고 `GW_EXTRA` 는 빈 값이다. 설정 줄도 추가되지 않는다.
- e2e echo(`switches/E2E_ECHO_ON`) 처리는 설치본 그대로다.

## 스위치가 있을 때 (⑤ 만)
- 허용 줄만 받는다. 그 밖의 줄이 있거나 overlay 가 없으면 시작하지 않는다(코드 1).
  - 허용 키: `plan_mode, plan_lead, plan_stale, plan_sync_none, plan_p0v, ruckig_ma60, ruckig_post_filter, ruckig_velocity_fit`
- overlay 를 source 한다. overlay 게이트웨이를 쓰고, `plan_mode: A1|A2` 면 `-p forward_plan:=true` 를 붙인다.
- 스위치 줄을 브리지 설정 맨 뒤에 덮어쓴다. 그래서 `--bridge-smooth` 의 같은 키도 바뀐다.
- run.log 에 `night1202 switch ON (...)` 가 남는다.
- 메인 PC 는 `--plan-pub 1` 로 보내야 계획 점과 header.stamp 가 들어온다.
  - 계획 형식이 아니면 브리지는 원래 목표 꺾은선 방식으로 돈다. 계획을 받기 전과 같다.

## 켜기 (한 줄, ⑤ 가 돌고 있지 않을 때) — 후보 1
```bash
! pgrep -f '^(/usr)?(/bin/)?bash [^-][^ ]*run_real_step3[.]sh' >/dev/null && [ "$(md5sum < ~/franka_ws/run/run_real_step3.sh | cut -d' ' -f1)" = d30526b22589541ab3c735e165174c8a ] && docker exec franka_ros2 test -f /ros2_ws/src/_plan_ws/install/local_setup.bash && cp -p ~/franka_ws/run/run_real_step3.sh ~/franka_ws/night1202/backup/run_real_step3_before_enable_$(date +%Y%m%d_%H%M%S).sh && cp ~/franka_ws/night1202/run_real_step3.plan_e2e.sh ~/franka_ws/run/run_real_step3.sh && printf 'plan_mode: A2\nplan_lead: 0.1\nplan_p0v: true\nruckig_velocity_fit: 2\nruckig_post_filter: 16\n' > ~/franka_ws/switches/BRIDGE_PLAN_ON && md5sum ~/franka_ws/run/run_real_step3.sh && echo ENABLED || echo "NOT ENABLED (run active, installed script changed since 12-02, or overlay missing)"
```
- 성공하면 md5 `596daaba06d4d46d5e93e1a768079dd2` 와 `ENABLED` 가 나온다.
- 후보 2 는 `ruckig_post_filter: 18` 이다.
- 스크립트만 바꾸고 모드는 끄려면 `printf ... > BRIDGE_PLAN_ON` 부분을 빼면 된다. 이 상태는 지금 설치본과 같다.
- **확인할 것**
  - run.log `night1202 switch ON (... -p forward_plan:=true, lines: plan_mode: A2;...)`
  - launch.log `night1202: plan_mode=A2 plan_lead=0.100 ... plan_p0v=1`, 끝에 `plan: mode 2 ... received N rejected 0`
  - `gw_live.csv.summary.txt` 의 `plans_forwarded=N`

## 모드만 끄기 (한 줄, 스크립트는 그대로)
```bash
mv ~/franka_ws/switches/BRIDGE_PLAN_ON ~/franka_ws/switches/BRIDGE_PLAN_ON.off_$(date +%H%M%S)
```
- 스위치 파일이 없으면 지금 설치본과 같은 명령, 바이너리, 설정으로 돈다.

## 되돌리기 (한 줄, 설치본으로)
```bash
! pgrep -f '^(/usr)?(/bin/)?bash [^-][^ ]*run_real_step3[.]sh' >/dev/null && cp ~/franka_ws/night1202/run_real_step3.installed_d30526b2.sh ~/franka_ws/run/run_real_step3.sh && { [ -e ~/franka_ws/switches/BRIDGE_PLAN_ON ] && mv ~/franka_ws/switches/BRIDGE_PLAN_ON ~/franka_ws/switches/BRIDGE_PLAN_ON.off_$(date +%H%M%S); true; } && md5sum ~/franka_ws/run/run_real_step3.sh
```
- md5 가 `d30526b22589541ab3c735e165174c8a` 이면 되돌아간 것이다.
- `E2E_ECHO_ON`, CPU governor, overlay 폴더는 건드리지 않는다. overlay 는 스위치가 없으면 쓰이지 않는다.
