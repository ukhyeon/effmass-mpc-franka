#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: the step-3 analysis for fake-hardware runs (no robot_state topic).
# In/out: result folder -> printed table and json.
# Why: real_run.sh --fake uses it.
"""[가짜 하드웨어 리허설용 사본, 2026-11-19] 원본 run/analyze_step3.py 를 복사해, robot_state가 없을 때만
debug 토픽(매 주기, debug_publish_every_n: 1)으로 같은 지표를 계산하는 부분을 더했다. robot_state가 있으면 원본과 같다.
  debug로 대신하는 값: 로봇 시간 = 컨트롤러가 적분에 쓴 dt [68]의 누적(빠진 debug 줄은 PC 시각 간격으로 채움),
  명령 각도 q_d = [69-75], 명령 속도·가속도 = [53-59], [60-66], 측정 각도 = [8-14], header 시각 = [0].
  robot_mode = 2(MOVE), 성공률 1, Franka 오류 필드는 없음(가짜 하드웨어).

원본 설명: 실물 3단계 bag 분석 (2026-11-19 작성). 호스트에서 ROS 없이 실행한다.

  python3 -I analyze_step3.py <bag 폴더> [--json <출력.json>] [--skip-start 3.0] [--launch-log <파일>]

- bag(sqlite3, cdr)을 읽기 전용으로 연다(immutable). bag 폴더와 그 안의 파일은 바꾸지 않는다.
- 메시지는 이 파일 안의 작은 CDR 해석기로 푼다. 형식 정의는 franka_msgs/msg/*.msg (FRANKA_MSGS_DIR)와 아래 BUILTIN.
- 가져다 쓴 것 (원본은 고치지 않음):
  - controller_dev/scripts/bag_to_npz_real.py: 읽는 토픽과 필드 (robot_state의 측정·명령 각도, time, 성공률, robot_mode, 오류 이름)
  - controller_dev/scripts/lag_real.py (position): 지연 = 0~400 ms를 1 ms 간격으로 바꿔 가며 x(t)와 g(t - s)의 RMS 차이가
    가장 작은 s. 시간축은 로봇 시간(time). 창 = 움직이기 시작한 뒤 skip_start s ~ 끝 0.5 s 전.
  - 자세별 속도 한계 식: fr3_mpc_bridge position_interpolator.hpp (libfranka 0.20.4 rate_limiting.h 식)

지표 (README.md 3절):
  1. 한계 위반: robot_state의 명령 각도 q_d를 로봇 시간축으로 후방 차분 -> 속도·가속도·저크. 사양과 비교한 위반 주기 수, 최대 비율.
     가속도·저크는 필요한 간격이 모두 1 ms(±0.1 ms)일 때만 계산한다(빠진 메시지 사이는 건너뛰고 수를 적는다).
     로봇이 직접 내는 dq_d, ddq_d의 최대 비율도 적는다. MOVE 상태(robot_mode 2)인 줄만 쓴다.
  2. 따라가기 지연: (b) 명령 q_d -> 실제 q (같은 메시지, 로봇 시간축). (a) 목표 토픽 -> q_d (목표는 bag 받은 시각,
     q_d는 header 시각. 두 시계가 같은 PC 시계라 ms 수준으로만 믿는다). 관절마다 전체 창 값 1개와,
     2 s 창(1 s 간격, 그 관절이 2 mrad 넘게 움직인 창만)별 값의 중앙값·최대.
  3. 로봇 시간 건너뜀: MOVE 줄 사이 로봇 시간 간격의 최대와 1 ms 넘는 횟수. bag에서 빠진 메시지도 간격으로 보이므로 상한 값이다.
  4. Franka 오류: current_errors, last_motion_errors에 true인 이름, robot_mode에 4(REFLEX)·5(USER_STOPPED)·6(AUTOMATIC_ERROR_RECOVERY),
     launch.log의 reflex·libfranka 오류 문장.
  통과 판정: 위반 0 (속도·가속도·저크) + Franka 오류 0 + 로봇 시간 건너뜀 최대 <= 5 ms.
  (있으면) debug 토픽의 보호 장치 횟수, 멈춤 시간, target_log.json의 도착 확인.
"""
import argparse
import json
import os
import pathlib
import re
import sqlite3
import struct
import sys

import numpy as np

FRANKA_MSGS_DIR = os.path.expanduser('~/franka_ws/franka_ros2/franka_msgs/msg')
NS = '/NS_1'
RS = f'{NS}/franka_robot_state_broadcaster/robot_state'
TARGET = f'{NS}/mpc_target_controller/target'
DEBUG = f'{NS}/mpc_target_controller/debug'

SPEC_DDQ, SPEC_DDDQ = 10.0, 5000.0
SPEC_DQ = np.array([2.62, 2.62, 2.62, 2.62, 5.26, 4.18, 5.26])
_UA = np.array([-0.30, -0.20, -0.20, -0.30, -0.35, -0.35, -0.35])
_UB = np.array([12.0, 5.17, 7.00, 8.00, 34.0, 11.0, 34.0])
_UC = np.array([2.75010, 1.79180, 2.90650, -0.1458, 2.81010, 4.52050, 3.01960])
_LA = -_UA
_LC = np.array([2.750100, 1.791800, 2.906500, 3.048100, 2.810100, -0.54092, 3.019600])
PASS_SKIP_MS = 5.0
ERROR_MODES = {4: 'REFLEX', 5: 'USER_STOPPED', 6: 'AUTOMATIC_ERROR_RECOVERY'}

# ------------------------------------------------------------------ CDR 해석기
BUILTIN = {
    'builtin_interfaces/Time': 'int32 sec\nuint32 nanosec',
    'std_msgs/Header': 'builtin_interfaces/Time stamp\nstring frame_id',
    'std_msgs/MultiArrayDimension': 'string label\nuint32 size\nuint32 stride',
    'std_msgs/MultiArrayLayout': 'MultiArrayDimension[] dim\nuint32 data_offset',
    'std_msgs/Float64MultiArray': 'MultiArrayLayout layout\nfloat64[] data',
    'sensor_msgs/JointState': 'std_msgs/Header header\nstring[] name\nfloat64[] position\nfloat64[] velocity\nfloat64[] effort',
    'geometry_msgs/Vector3': 'float64 x\nfloat64 y\nfloat64 z',
    'geometry_msgs/Point': 'float64 x\nfloat64 y\nfloat64 z',
    'geometry_msgs/Quaternion': 'float64 x\nfloat64 y\nfloat64 z\nfloat64 w',
    'geometry_msgs/Pose': 'Point position\nQuaternion orientation',
    'geometry_msgs/PoseStamped': 'std_msgs/Header header\nPose pose',
    'geometry_msgs/Twist': 'Vector3 linear\nVector3 angular',
    'geometry_msgs/TwistStamped': 'std_msgs/Header header\nTwist twist',
    'geometry_msgs/Accel': 'Vector3 linear\nVector3 angular',
    'geometry_msgs/AccelStamped': 'std_msgs/Header header\nAccel accel',
    'geometry_msgs/Wrench': 'Vector3 force\nVector3 torque',
    'geometry_msgs/WrenchStamped': 'std_msgs/Header header\nWrench wrench',
    'geometry_msgs/Inertia': 'float64 m\nVector3 com\nfloat64 ixx\nfloat64 ixy\nfloat64 ixz\nfloat64 iyy\nfloat64 iyz\nfloat64 izz',
    'geometry_msgs/InertiaStamped': 'std_msgs/Header header\nInertia inertia',
}
PRIM = {'bool': ('?', 1), 'byte': ('B', 1), 'char': ('B', 1), 'int8': ('b', 1), 'uint8': ('B', 1),
        'int16': ('h', 2), 'uint16': ('H', 2), 'int32': ('i', 4), 'uint32': ('I', 4),
        'int64': ('q', 8), 'uint64': ('Q', 8), 'float32': ('f', 4), 'float64': ('d', 8)}
_SCHEMA = {}


def _schema(full):
    if full in _SCHEMA:
        return _SCHEMA[full]
    pkg = full.split('/')[0]
    if full in BUILTIN:
        text = BUILTIN[full]
    elif pkg == 'franka_msgs':
        text = open(os.path.join(FRANKA_MSGS_DIR, full.split('/')[-1] + '.msg')).read()
    else:
        raise KeyError(f'no definition for {full}')
    fields = []
    for line in text.splitlines():
        line = line.split('#')[0].strip()
        if not line or '=' in line:
            continue
        typ, name = line.split()[:2]
        arr = None
        m = re.match(r'(.+)\[(\d*)\]$', typ)
        if m:
            typ, n = m.group(1), m.group(2)
            arr = int(n) if n else -1
        if typ not in PRIM and typ != 'string':
            typ = typ.replace('/msg/', '/')
            if '/' not in typ:
                typ = f'{pkg}/{typ}'
        fields.append((typ, name, arr))
    _SCHEMA[full] = fields
    return fields


def _decode(typ, b, o):
    """(값, 다음 위치). o는 캡슐 헤더 4바이트 뒤 기준 위치 + 4."""
    if typ in PRIM:
        fmt, size = PRIM[typ]
        o += (-(o - 4)) % size
        return struct.unpack_from('<' + fmt, b, o)[0], o + size
    if typ == 'string':
        o += (-(o - 4)) % 4
        n = struct.unpack_from('<I', b, o)[0]
        return b[o + 4:o + 4 + n - 1].decode('utf-8', 'replace'), o + 4 + n
    out = {}
    for ftyp, name, arr in _schema(typ):
        if arr is None:
            out[name], o = _decode(ftyp, b, o)
            continue
        if arr == -1:
            o += (-(o - 4)) % 4
            n = struct.unpack_from('<I', b, o)[0]
            o += 4
        else:
            n = arr
        if ftyp in PRIM and ftyp != 'bool':
            fmt, size = PRIM[ftyp]
            if n:
                o += (-(o - 4)) % size
            out[name] = list(struct.unpack_from(f'<{n}{fmt}', b, o))
            o += n * size
        else:
            vals = []
            for _ in range(n):
                v, o = _decode(ftyp, b, o)
                vals.append(v)
            out[name] = vals
    return out, o


def decode(full_type, blob):
    v, _ = _decode(full_type.replace('/msg/', '/'), blob, 4)
    return v


def read_bag(bag_dir, topics):
    """{topic: [(bag 받은 시각 s, 메시지 dict)]}. sqlite를 읽기 전용(immutable)으로 연다."""
    db = sorted(pathlib.Path(bag_dir).glob('*.db3'))
    if not db:
        sys.exit(f'no .db3 in {bag_dir}')
    out = {t: [] for t in topics}
    for f in db:
        con = sqlite3.connect(f.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)
        tmap = {r[0]: (r[1], r[2]) for r in con.execute('select id, name, type from topics')}
        for tid, (name, typ) in tmap.items():
            if name not in out:
                continue
            for ts, data in con.execute('select timestamp, data from messages where topic_id=? order by timestamp', (tid,)):
                out[name].append((ts * 1e-9, decode(typ, bytes(data))))
        con.close()
    return out


def debug_as_robot_state(dbg):
    """(가짜 하드웨어) debug 줄을 robot_state 모양의 dict로 바꾼다."""
    d = np.array([m['data'] for _, m in dbg])
    hdr = d[:, 0]
    dt = d[:, 68]
    steps = np.concatenate([[1], np.maximum(1, np.round(np.diff(hdr) / 1e-3)).astype(int)])
    T = np.cumsum(steps * dt)
    out = []
    no_err = {}
    for k in range(len(d)):
        sec = int(hdr[k]); nsec = int(round((hdr[k] - sec) * 1e9))
        out.append((hdr[k], dict(time=float(T[k]), header=dict(stamp=dict(sec=sec, nanosec=nsec)),
                                 measured_joint_state=dict(position=list(d[k, 8:15])),
                                 desired_joint_state=dict(position=list(d[k, 69:76]), velocity=list(d[k, 53:60])),
                                 ddq_d=list(d[k, 60:67]), robot_mode=2, control_command_success_rate=1.0,
                                 current_errors=no_err, last_motion_errors=no_err)))
    return out


# ------------------------------------------------------------------ 지표
def vel_limits(q):
    up = np.minimum(SPEC_DQ, np.maximum(0.0, _UA + np.sqrt(np.maximum(0.0, _UB * (_UC - q)))))
    lo = np.maximum(-SPEC_DQ, np.minimum(0.0, _LA - np.sqrt(np.maximum(0.0, _UB * (_LC + q)))))
    return up, lo


def vel_ratio(v, q):
    up, lo = vel_limits(q)
    return np.where(v >= 0, v / np.maximum(up, 1e-9), v / np.minimum(lo, -1e-9))


def limit_check(T, qd, dqd, ddqd):
    dt = np.diff(T)
    v = np.diff(qd, axis=0) / dt[:, None]                     # v[k] : 줄 k -> k+1
    vr = vel_ratio(v, qd[1:])
    ok = np.abs(dt - 1e-3) <= 1e-4                            # 1 ms 간격인가
    a = np.diff(v, axis=0) / dt[1:, None]
    a_ok = ok[1:] & ok[:-1]
    j = np.diff(a, axis=0) / dt[2:, None]
    j_ok = a_ok[1:] & a_ok[:-1]
    ar = np.abs(a[a_ok]) / SPEC_DDQ
    jr = np.abs(j[j_ok]) / SPEC_DDDQ
    return dict(
        n_vel=int((vr > 1.0).any(1).sum()), n_acc=int((ar > 1.0).any(1).sum()), n_jerk=int((jr > 1.0).any(1).sum()),
        max_vel_ratio=float(vr.max()) if vr.size else 0.0,
        max_acc_ratio=float(ar.max()) if ar.size else 0.0,
        max_jerk_ratio=float(jr.max()) if jr.size else 0.0,
        max_vel_ratio_joint=np.round(vr.max(0), 4).tolist() if vr.size else [],
        max_acc_joint=np.round(np.abs(a[a_ok]).max(0), 4).tolist() if ar.size else [],
        max_jerk_joint=np.round(np.abs(j[j_ok]).max(0), 2).tolist() if jr.size else [],
        acc_rows_skipped=int((~a_ok).sum()), jerk_rows_skipped=int((~j_ok).sum()),
        robot_dq_d_max_ratio=float(np.abs(vel_ratio(dqd, qd)).max()),
        robot_ddq_d_max_ratio=float(np.abs(ddqd).max() / SPEC_DDQ))


def best_lag(t, x, gt, g, max_ms=400, demean=False):
    """x(t)와 g(t - s)의 RMS 차이가 가장 작은 s (ms, 0~max_ms). lag_real.py와 같은 방법."""
    s = np.arange(0, max_ms + 1) / 1000.0
    gs = np.interp(t[None, :] - s[:, None], gt, g)
    e = x[None, :] - gs
    if demean:
        e = e - e.mean(1, keepdims=True)
    r = np.sqrt(np.mean(e ** 2, axis=1))
    k = int(np.argmin(r))
    return k, float(r[k])


def lag_table(t, x, gt, g, t_lo, t_hi, min_ptp=2e-3, win=2.0, step=1.0):
    """관절별: 전체 창 지연, 2 s 창별 지연의 중앙값·최대·창 수."""
    w = (t >= t_lo) & (t <= t_hi)
    res = dict(window_s=[float(t_lo), float(t_hi)], n_rows=int(w.sum()), joints=[])
    if w.sum() < 100:
        return res
    # 7개 합침 (lag_real.py의 "합친 지연"): 관절을 이어 붙여 같은 s로 계산
    s = np.arange(0, 401) / 1000.0
    rms = np.zeros(len(s))
    for jn in range(7):
        gs = np.interp(t[w][None, :] - s[:, None], gt, g[:, jn])
        rms += np.mean((x[w][:, jn][None, :] - gs) ** 2, axis=1)
    res['combined_ms'] = int(np.argmin(rms))
    for jn in range(7):
        whole, whole_rms = best_lag(t[w], x[w][:, jn], gt, g[:, jn])
        per = []
        a = t_lo
        while a + win <= t_hi + 1e-9:
            ww = (t >= a) & (t < a + win)
            gw = (gt >= a) & (gt < a + win)
            if ww.sum() > 100 and gw.sum() > 1 and np.ptp(g[gw, jn]) >= min_ptp:
                per.append(best_lag(t[ww], x[ww][:, jn], gt, g[:, jn])[0])
            a += step
        res['joints'].append(dict(joint=jn + 1, whole_ms=whole, whole_rms_mrad=round(whole_rms * 1e3, 4),
                                  n_windows=len(per),
                                  median_ms=float(np.median(per)) if per else None,
                                  max_ms=int(max(per)) if per else None))
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('--json')
    ap.add_argument('--skip-start', type=float, default=3.0, help='움직이기 시작한 뒤 지연 창에서 뺄 시간 s')
    ap.add_argument('--launch-log')
    a = ap.parse_args()
    run_dir = os.path.dirname(os.path.abspath(a.bag.rstrip('/')))

    msgs = read_bag(a.bag, [RS, TARGET, DEBUG])
    rs = msgs[RS]
    if not rs and msgs[DEBUG]:
        rs = debug_as_robot_state(msgs[DEBUG])
        print(f'(fake) no {RS}: using {DEBUG} ({len(rs)} rows) as robot_state')
    if not rs:
        sys.exit(f'no {RS} in bag')
    T = np.array([m['time'] for _, m in rs])
    keep = np.concatenate([[True], np.diff(T) > 0])            # 같은 로봇 시간이 다시 온 줄은 뺀다 (lag_real.py와 같음)
    rs = [r for r, k in zip(rs, keep) if k]
    T = T[keep]
    hdr = np.array([m['header']['stamp']['sec'] + m['header']['stamp']['nanosec'] * 1e-9 for _, m in rs])
    q = np.array([m['measured_joint_state']['position'][:7] for _, m in rs])
    qd = np.array([m['desired_joint_state']['position'][:7] for _, m in rs])
    dqd = np.array([m['desired_joint_state']['velocity'][:7] for _, m in rs])
    ddqd = np.array([m['ddq_d'] for _, m in rs])
    mode = np.array([m['robot_mode'] for _, m in rs])
    sr = np.array([m['control_command_success_rate'] for _, m in rs])
    err_cur, err_last = set(), set()
    for _, m in rs:
        err_cur.update(k for k, v in m['current_errors'].items() if v)
        err_last.update(k for k, v in m['last_motion_errors'].items() if v)

    R = dict(bag=os.path.abspath(a.bag), rows=len(rs), duration_s=float(T[-1] - T[0]))
    mv = mode == 2
    R['robot_mode_counts'] = {int(k): int((mode == k).sum()) for k in np.unique(mode)}
    # MOVE 줄만 (MOVE가 끊긴 곳에서 나눔)
    idx = np.where(mv)[0]
    segs = np.split(idx, np.where(np.diff(idx) > 1)[0] + 1) if len(idx) else []
    lim = None
    gaps = []
    for s in segs:
        if len(s) < 4:
            continue
        c = limit_check(T[s], qd[s], dqd[s], ddqd[s])
        gaps.append(np.diff(T[s]))
        if lim is None:
            lim = c
        else:
            for k in ('n_vel', 'n_acc', 'n_jerk', 'acc_rows_skipped', 'jerk_rows_skipped'):
                lim[k] += c[k]
            for k in ('max_vel_ratio', 'max_acc_ratio', 'max_jerk_ratio', 'robot_dq_d_max_ratio', 'robot_ddq_d_max_ratio'):
                lim[k] = max(lim[k], c[k])
    R['limits'] = lim or {}
    g = np.concatenate(gaps) if gaps else np.array([1e-3])
    R['robot_time'] = dict(max_gap_ms=float(g.max() * 1e3), n_gap_over_1ms=int((g > 1.5e-3).sum()),
                           note='bag에서 빠진 메시지도 간격으로 보이므로 상한 값')
    srm = sr[mv & (sr > 0)]
    R['success_rate'] = dict(min=float(srm.min()) if srm.size else None, mean=float(srm.mean()) if srm.size else None,
                             zero_rows_in_move=int((mv & (sr == 0)).sum()))

    # Franka 오류
    log_path = a.launch_log or os.path.join(run_dir, 'launch.log')
    log_hits = []
    if os.path.exists(log_path):
        for line in open(log_path, errors='replace'):
            # "libfranka: Setting thread priority ..." 같은 INFO 줄은 빼고, 오류 낱말이 있는 줄만 센다
            if re.search(r'reflex|aborted|ControlException|_violation|discontinuity', line, re.I) or \
                    ('[ERROR]' in line and 'libfranka' in line.lower()):
                log_hits.append(line.strip()[:200])
    bad_modes = {ERROR_MODES[k]: v for k, v in R['robot_mode_counts'].items() if k in ERROR_MODES}
    R['franka_errors'] = dict(current_errors=sorted(err_cur), last_motion_errors=sorted(err_last), error_modes=bad_modes,
                              launch_log=log_path if os.path.exists(log_path) else None, launch_log_hits=log_hits[:10])
    n_err = len(err_cur) + len(err_last) + len(bad_modes) + len(log_hits)

    # 따라가기 지연 창: 명령이 움직이기 시작한 뒤 skip_start ~ 마지막으로 움직인 때 (최대 끝 0.5 s 전)
    moving = np.where(np.abs(qd - qd[0]).max(1) > 1e-6)[0]
    lag = {}
    if len(moving):
        chg = np.where(np.abs(np.diff(qd, axis=0)).max(1) > 1e-9)[0]
        t_lo = T[moving[0]] + a.skip_start
        t_hi = min(T[chg[-1] + 1], T[-1] - 0.5)
        lag['cmd_to_actual'] = lag_table(T, q, T, qd, t_lo, t_hi)
        tg = msgs[TARGET]
        if tg:
            tt = np.array([t for t, _ in tg])
            tq = np.array([m['data'][:7] for _, m in tg])
            # q_d(header 시각) 와 목표(bag 받은 시각, 같은 PC 시계). 창은 위 창을 header 시각으로 옮긴 것
            h_lo = np.interp(t_lo, T, hdr)
            h_hi = np.interp(t_hi, T, hdr)
            lag['target_to_cmd'] = lag_table(hdr, qd, tt, tq, h_lo, h_hi)
    R['lag'] = lag

    # (있으면) debug, 멈춤 시간, 도착 확인
    dbg = msgs[DEBUG]
    if dbg:
        last = dbg[-1][1]['data']
        R['debug_last'] = dict(counters=dict(zip(['targets', 'pos_lim', 'vel_lim', 'err_lim', 'tau_lim', 'rate_lim',
                                                  'timeouts', 'bad_state'], [int(x) for x in last[36:44]])),
                               monitor_over=[int(x) for x in last[76:79]], monitor_ratio=[round(x, 3) for x in last[79:82]])
    if msgs[TARGET] and dbg:
        t_last = msgs[TARGET][-1][0]
        dt_hold = next((d[0] - t_last for d in dbg if d[0] > t_last and d[1]['data'][44] == 1.0), None)
        after = np.where(hdr > t_last)[0]
        still = after[np.abs(dqd[after]).max(1) < 1e-4] if len(after) else after
        R['stop'] = dict(to_hold_s=dt_hold, to_cmd_velocity_zero_s=float(hdr[still[0]] - t_last) if len(still) else None,
                         note='bag 받은 시각 기준')
    tl = os.path.join(run_dir, 'target_log.json')
    if os.path.exists(tl):
        R['arrival'] = json.load(open(tl)).get('result')

    lim = R['limits']
    viol = (lim.get('n_vel', 0) + lim.get('n_acc', 0) + lim.get('n_jerk', 0)) if lim else None
    R['pass'] = dict(violations_zero=viol == 0, franka_errors_zero=n_err == 0,
                     robot_time_gap_ok=R['robot_time']['max_gap_ms'] <= PASS_SKIP_MS)
    R['pass']['PASS'] = all(R['pass'].values())

    # ---- 출력
    print(f"bag: {R['bag']}  ({R['rows']} rows, {R['duration_s']:.1f} s, robot_mode {R['robot_mode_counts']})")
    if lim:
        print(f"한계 위반 (q_d 재차분, 로봇 시간): 속도/가속도/저크 = {lim['n_vel']}/{lim['n_acc']}/{lim['n_jerk']} 주기, "
              f"최대 비율 {lim['max_vel_ratio']:.3f}/{lim['max_acc_ratio']:.3f}/{lim['max_jerk_ratio']:.3f} "
              f"(가속도·저크 건너뛴 줄 {lim['acc_rows_skipped']}/{lim['jerk_rows_skipped']})")
        print(f"  로봇 dq_d, ddq_d 최대 비율 {lim['robot_dq_d_max_ratio']:.3f} / {lim['robot_ddq_d_max_ratio']:.3f}")
    print(f"로봇 시간 건너뜀: 최대 {R['robot_time']['max_gap_ms']:.1f} ms, 1 ms 넘은 횟수 {R['robot_time']['n_gap_over_1ms']}  "
          f"| 성공률 최소 {R['success_rate']['min']}, 평균 {R['success_rate']['mean']}")
    fe = R['franka_errors']
    print(f"Franka 오류: current {fe['current_errors']} last {fe['last_motion_errors']} modes {fe['error_modes']} "
          f"launch.log {len(fe['launch_log_hits'])}줄 ({fe['launch_log']})")
    for key, title in (('cmd_to_actual', '명령 q_d -> 실제'), ('target_to_cmd', '목표 -> 명령 q_d')):
        if key not in lag:
            continue
        L = lag[key]
        print(f"지연 {title}: 창 {L['window_s'][1] - L['window_s'][0]:.1f} s, 7개 합침 {L.get('combined_ms')} ms")
        for jr in L['joints']:
            print(f"  J{jr['joint']}: 전체 {jr['whole_ms']} ms (RMS {jr['whole_rms_mrad']} mrad) | 2 s 창 {jr['n_windows']}개 "
                  f"중앙값 {jr['median_ms']} ms, 최대 {jr['max_ms']} ms")
    for k in ('debug_last', 'stop', 'arrival'):
        if k in R:
            print(f'{k}: {R[k]}')
    print(f"판정: {'통과' if R['pass']['PASS'] else '불통과'}  {R['pass']}")
    if a.json:
        with open(a.json, 'w') as f:
            json.dump(R, f, indent=1, ensure_ascii=False, default=float)
        print('saved', a.json)


if __name__ == '__main__':
    main()
