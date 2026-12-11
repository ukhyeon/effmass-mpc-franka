#!/usr/bin/env python3
# Design memo (public repo, 2026-12)
# Role: control-PC part of the end-to-end latency: gateway receive, bridge use and robot response from the e2e echo bag.
# In/out: result folder with e2e_echo_bag_* -> per-segment times (json).
# Why: with the main-PC time tags it gives the per-segment reaction latency of docs/LATENCY.md.
"""e2e_ctrl_ana.py - control-PC part of the end-to-end latency (night1130, 2026-11-30). Read only.

usage:
  python3 -I e2e_ctrl_ana.py <result folder> [--json OUT.json] [--stdout]
    <result folder> = .../<stamp>_main_c1k/5_live_ruckig  (or the session folder that contains 5_live_ruckig)
    default output: ~/franka_ws/latency/e2e_out/<session>_e2e_ctrl.json ; --stdout prints only the JSON on stdout
    (for: ssh <ctrl pc> 'python3 -I ~/franka_ws/latency/e2e_ctrl_ana.py <dir> --stdout' > e2e_ctrl.json)
  --pair-fallback (night1203, added to this file 2026-12-04, default off): when fewer than half of the echoes pair with gateway rows by
    header.stamp == t_pub_main (echo [1]), pair again by header.stamp == t_js_ctrl (echo [2]) -- the --plan-pub runs
    stamp the trajectory with the joint-state time. The key used is written to echo_check.pair_key (+ pair counts).
    Off: output identical to before (backup night1204/backup/e2e_ctrl_ana.py.orig_20261204).

Clock: every time used here is this PC's system clock (CLOCK_REALTIME): gateway recv/pub_sys_ns, bag receive times,
bridge debug d[0] (ros2_control update time), robot_state / joint_states header stamps. Durations measured on the main
PC (echo [3], [4]) are lengths, not times, so no clock sync is needed.

Inputs in the folder (all optional except gw_live.csv and bag_*):
  gw_live.csv              gateway: seq, recv_sys_ns, recv_steady_ns, stamp_ns (main PC header.stamp), pub_sys_ns, status
  bag_<HHMMSS>/            /NS_1/mpc_target_controller/{target,debug} (+ robot_state on the real robot)
  e2e_echo_bag_<HHMMSS>/   /mpc/e2e_echo (Float64MultiArray, seconds):
                           [0] step [1] t_pub_main [2] t_js_ctrl [3] d_js_to_pub [4] d_cap_to_pub (NaN = no person)

Segments (ms; n, mean, p50, p95, p99, max):
  net_rtt              (echo bag receive - t_js_ctrl) - d_js_to_pub. = joint_states relay in the gateway + network to the
                       main PC + main PC receive/publish overheads not inside d_js_to_pub + network back + bag receive.
  net_one_way_est      net_rtt / 2 (assumes a symmetric path; not measured)
  js_stamp_to_echo_rx  echo bag receive - t_js_ctrl (state stamp -> echo back here, includes MPC time)
  main_d_js_to_pub, main_d_cap_to_pub   pass-through of echo [3], [4] (main PC lengths), for e2e_ana.py
  loop_js_stamp_to_gw_recv, net_rtt_via_target   only when echoes pair with gateway rows (t_pub_main == stamp_ns)
  gw_recv_to_pub       gateway inside (same as seg_latency.py (b))
  gw_pub_to_bridge_use gateway publish -> bridge cycle that used the target (debug d0 - d45, seg_latency.py (d))
  gw_recv_to_bridge_use
  target_recv_to_cmd   gateway receive -> bridge position command (debug d[69-75] = command after post filter,
                       i.e. smoothing included). Lag = shift s (0..150 ms, 1 ms) that minimises the RMS between the
                       command and the target polyline at gateway receive times, summed over moving joints, per 2 s
                       window (0.5 s step). Percentiles are over windows (the same estimator as analyze_step3.py
                       target_to_cmd / seg_latency.py (g), but windowed and with gateway receive times).
  target_recv_to_robot_qd  same with robot_state q_d (1 kHz, real robot only; = command + 1 cycle)
  cmd_to_motion        command q_d -> measured q, same window method, 0..40 ms. Real: robot_state (1 kHz);
                       fake hardware (no robot_state): debug cmd -> debug q (100 Hz).
"""
import argparse
import csv
import glob
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.expanduser('~/franka_ws/run'))
import analyze_step3 as A  # noqa: E402  (bag reader + CDR decoder, read only)

ECHO = '/mpc/e2e_echo'
VERSION = 'night1130-1'


def stats(x, definition, unit=1e3):
    x = np.asarray(x, float)
    x = x[np.isfinite(x)]
    r = dict(n=int(len(x)), definition=definition)
    if len(x):
        r.update(mean=float(x.mean() * unit), p50=float(np.percentile(x, 50) * unit),
                 p95=float(np.percentile(x, 95) * unit), p99=float(np.percentile(x, 99) * unit),
                 min=float(x.min() * unit), max=float(x.max() * unit))
    return r


def win_lags(tc, xc, tr, xr, lo, hi, max_ms, win=2.0, step=0.5, min_ptp=2e-3):
    """Per window [w0, w0 + win): shift s minimising sum_j mean((xc_j(t) - xr_j(t - s))^2) over joints whose
    reference moves >= min_ptp inside the window. Returns (lags in s, number at the search edge)."""
    s = np.arange(0, max_ms + 1) / 1000.0
    out, edge = [], 0
    w0 = lo
    while w0 + win <= hi + 1e-9:
        m = (tc >= w0) & (tc < w0 + win)
        mr = (tr >= w0 - max_ms / 1000.0) & (tr < w0 + win)
        if m.sum() >= 20 and mr.sum() >= 2:
            js = [j for j in range(xr.shape[1]) if np.ptp(xr[mr, j]) >= min_ptp]
            if js:
                rms = np.zeros(len(s))
                for j in js:
                    g = np.interp(tc[m][None, :] - s[:, None], tr, xr[:, j])
                    rms += np.mean((xc[m, j][None, :] - g) ** 2, axis=1)
                k = int(np.argmin(rms))
                edge += int(k == len(s) - 1)
                out.append(s[k])
        w0 += step
    return np.array(out), edge


def find_run(path):
    p = os.path.abspath(path.rstrip('/'))
    if not os.path.exists(os.path.join(p, 'gw_live.csv')) and os.path.isdir(os.path.join(p, '5_live_ruckig')):
        p = os.path.join(p, '5_live_ruckig')
    return p


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('result')
    ap.add_argument('--json')
    ap.add_argument('--stdout', action='store_true')
    ap.add_argument('--pair-fallback', action='store_true',
                    help='if < 1/2 of echoes pair by t_pub_main, pair by t_js_ctrl (plan-pub runs); default off')
    a = ap.parse_args()
    D = find_run(a.result)
    log = (lambda *x: print(*x, file=sys.stderr)) if a.stdout else print
    R = dict(tool='e2e_ctrl_ana.py', version=VERSION, result_dir=D,
             clock='control PC system clock (CLOCK_REALTIME); main PC values are lengths only', units='ms',
             segments={}, notes=[])
    S = R['segments']

    # ---- gateway CSV
    g = np.array([[float(r['seq']), float(r['recv_sys_ns']), float(r['stamp_ns']), float(r['pub_sys_ns']), float(r['status'])]
                  for r in csv.DictReader(open(os.path.join(D, 'gw_live.csv')))])
    g = g[g[:, 4] == 0]
    recv, stamp, pub = g[:, 1] * 1e-9, g[:, 2] * 1e-9, g[:, 3] * 1e-9

    # ---- main bag
    bags = sorted(b for b in glob.glob(os.path.join(D, 'bag_*')) if os.path.isdir(b) and not os.path.basename(b).startswith('bag_js'))
    m = A.read_bag(bags[0], [A.TARGET, A.DEBUG, A.RS])
    tgt, dbg, rs = m[A.TARGET], m[A.DEBUG], m[A.RS]
    # ---- echo bag
    eb = sorted(b for b in glob.glob(os.path.join(D, 'e2e_echo_bag_*')) if os.path.isdir(b))
    echo = A.read_bag(eb[0], [ECHO])[ECHO] if eb else []
    R['inputs'] = dict(gw_rows=int(len(g)), bag=bags[0], bag_target=len(tgt), debug=len(dbg), robot_state=len(rs),
                       echo_bag=eb[0] if eb else None, echo=len(echo))
    log(f"{D}: gw {len(g)}, target {len(tgt)}, debug {len(dbg)}, robot_state {len(rs)}, echo {len(echo)}")

    # ---- 1. network round trip from the echo
    if echo:
        e_rx = np.array([t for t, _ in echo])
        E = np.array([list(x['data'][:5]) + [np.nan] * max(0, 5 - len(x['data'])) for _, x in echo], float)
        rtt = (e_rx - E[:, 2]) - E[:, 3]
        S['net_rtt'] = stats(rtt, '(echo bag receive - t_js_ctrl) - d_js_to_pub')
        S['net_one_way_est'] = stats(rtt / 2, 'net_rtt / 2 (symmetric path assumed)')
        S['js_stamp_to_echo_rx'] = stats(e_rx - E[:, 2], 'echo bag receive - t_js_ctrl (includes main PC time)')
        S['main_d_js_to_pub'] = stats(E[:, 3], 'echo [3] d_js_to_pub, main PC length (pass-through)')
        S['main_d_cap_to_pub'] = stats(E[:, 4], 'echo [4] d_cap_to_pub, main PC length, NaN rows dropped (pass-through)')
        S['main_d_cap_to_pub']['nan_rows'] = int(np.isnan(E[:, 4]).sum())
        steps = E[:, 0]
        R['echo_check'] = dict(step_first=float(steps[0]), step_last=float(steps[-1]),
                               step_gaps=int((np.diff(steps) > 1).sum()), negative_rtt=int((rtt < 0).sum()))
        if (rtt < 0).any():
            R['notes'].append('negative net_rtt rows: t_js_ctrl or d_js_to_pub is not what the layout says')
        # pair echoes with gateway rows when the trajectory header.stamp equals t_pub_main (within 0.5 ms)
        order = np.argsort(stamp)

        def pair(col):   # gateway row whose header.stamp is nearest to echo column col, within 0.5 ms
            k = np.clip(np.searchsorted(stamp[order], E[:, col]), 1, len(stamp) - 1)
            cand = np.stack([order[k - 1], order[k]], 1)
            best = cand[np.arange(len(k)), np.argmin(np.abs(stamp[cand] - E[:, col][:, None]), 1)]
            return best, np.abs(stamp[best] - E[:, col]) < 5e-4
        best, ok = pair(1)
        R['echo_check']['paired_with_gateway'] = int(ok.sum())
        key = 't_pub_main'
        if a.pair_fallback:
            R['echo_check']['paired_by_t_pub_main'] = int(ok.sum())
            if ok.sum() < 0.5 * len(E):
                best2, ok2 = pair(2)
                R['echo_check']['paired_by_t_js_ctrl'] = int(ok2.sum())
                if ok2.sum() > ok.sum():
                    best, ok, key = best2, ok2, 't_js_ctrl'
                    R['echo_check']['paired_with_gateway'] = int(ok.sum())
            R['echo_check']['pair_key'] = key
            R['echo_check']['pair_rule'] = ('header.stamp == t_pub_main (echo [1]); if < 1/2 paired, '
                                            'header.stamp == t_js_ctrl (echo [2]); within 0.5 ms')
        if ok.sum() >= 0.5 * len(E):
            gi = best[ok]
            S['loop_js_stamp_to_gw_recv'] = stats(recv[gi] - E[ok, 2], 'gw recv - t_js_ctrl (state stamp -> target here, '
                                                  f'paired by header.stamp == {key})')
            S['net_rtt_via_target'] = stats(recv[gi] - E[ok, 2] - E[ok, 3], '(gw recv - t_js_ctrl) - d_js_to_pub')
            S['echo_rx_minus_gw_recv'] = stats(e_rx[ok] - recv[gi], 'parallel paths check: echo bag receive - gw recv')
        else:
            R['notes'].append(f'echo not paired with gateway rows ({int(ok.sum())}/{len(E)}): header.stamp != t_pub_main'
                              + (' (nor t_js_ctrl)' if a.pair_fallback else ''))
    else:
        R['notes'].append('no e2e_echo_bag_* or no /mpc/e2e_echo messages: network segments not computed')

    # ---- 2. inside the control PC: gateway and bridge use (seg_latency.py (b), (d))
    S['gw_recv_to_pub'] = stats(pub - recv, 'gateway pub_sys - recv_sys')
    d0 = np.array([x['data'][0] for _, x in dbg])
    cnt = np.array([x['data'][36] for _, x in dbg])
    tsn = np.array([x['data'][45] for _, x in dbg])
    use = {}
    for i in range(1, len(dbg)):
        if cnt[i] == cnt[i - 1] + 1 and tsn[i] < 0.0105:
            use[int(cnt[i])] = d0[i] - tsn[i]
    ks = np.array(sorted(k for k in use if 1 <= k <= len(pub)), int)
    if len(ks):
        u = np.array([use[k] for k in ks])
        S['gw_pub_to_bridge_use'] = stats(u - pub[ks - 1], 'bridge use cycle (debug d0 - d45) - gw pub; '
                                          'k-th bridge target = k-th gateway row (rejected 0)')
        S['gw_recv_to_bridge_use'] = stats(u - recv[ks - 1], 'bridge use cycle - gw recv')
        R['bridge_use_coverage'] = f'{len(ks)}/{len(pub)} targets (debug 100 Hz, one new target between samples)'
    if (cnt[-1] if len(cnt) else 0) != len(pub):
        R['notes'].append(f'bridge target count {int(cnt[-1]) if len(cnt) else 0} != gateway rows {len(pub)}')

    # ---- 3. target receive -> command (smoothing included), command -> motion
    if len(tgt) == len(recv):
        tq = np.array([x['data'][:7] for _, x in tgt])
        tr = recv
        tref = 'gateway recv_sys_ns (bag target values by order)'
    else:
        tq = np.array([x['data'][:7] for _, x in tgt])
        tr = np.array([t for t, _ in tgt])
        tref = 'bag receive time of the target (gateway rows and bag targets differ in count)'
        R['notes'].append(tref)
    lo, hi = tr[0] + 1.0, tr[-1]
    cmd = np.array([x['data'][69:76] for _, x in dbg])
    lag, edge = win_lags(d0, cmd, tr, tq, lo, hi, 150)
    S['target_recv_to_cmd'] = stats(lag, f'windowed lag, target at {tref} -> bridge command (debug d[69-75], after post '
                                    'filter), 2 s windows / 0.5 s step, 0..150 ms')
    S['target_recv_to_cmd']['at_search_edge'] = edge
    wl, _ = win_lags(d0, cmd, tr, tq, lo, hi, 150, win=hi - lo, step=hi - lo + 1)
    S['target_recv_to_cmd']['whole_window_ms'] = float(wl[0] * 1e3) if len(wl) else None
    if rs:
        T = np.array([x['time'] for _, x in rs])
        keep = np.concatenate([[True], np.diff(T) > 0])
        rs = [x for x, k in zip(rs, keep) if k]
        hdr = np.array([x['header']['stamp']['sec'] + x['header']['stamp']['nanosec'] * 1e-9 for _, x in rs])
        qd = np.array([x['desired_joint_state']['position'][:7] for _, x in rs])
        q = np.array([x['measured_joint_state']['position'][:7] for _, x in rs])
        mode = np.array([x['robot_mode'] for _, x in rs])
        mv = mode == 2
        lag2, edge2 = win_lags(hdr[mv], qd[mv], tr, tq, lo, hi, 150)
        S['target_recv_to_robot_qd'] = stats(lag2, 'windowed lag, target -> robot_state q_d (header time, 1 kHz) = command + 1 cycle')
        S['target_recv_to_robot_qd']['at_search_edge'] = edge2
        lag3, edge3 = win_lags(hdr[mv], q[mv], hdr[mv], qd[mv], lo, hi, 40)
        S['cmd_to_motion'] = stats(lag3, 'windowed lag, q_d -> measured q (robot_state, header time, 1 kHz), 0..40 ms')
        S['cmd_to_motion']['at_search_edge'] = edge3
        S['cmd_to_motion']['source'] = 'robot_state'
    else:
        qm = np.array([x['data'][8:15] for _, x in dbg])
        lag3, edge3 = win_lags(d0, qm, d0, cmd, lo, hi, 40)
        S['cmd_to_motion'] = stats(lag3, 'windowed lag, bridge command -> bridge measured q (debug 100 Hz; fake hardware, '
                                   'no robot_state)')
        S['cmd_to_motion']['at_search_edge'] = edge3
        S['cmd_to_motion']['source'] = 'debug (fake hardware)'
        R['notes'].append('no robot_state (fake hardware): cmd_to_motion from debug 100 Hz, target_recv_to_robot_qd skipped')

    # ---- output
    for k, v in S.items():
        if v.get('n'):
            log(f"{k:26s} n={v['n']:5d} p50 {v['p50']:8.3f} p95 {v['p95']:8.3f} p99 {v['p99']:8.3f} max {v['max']:8.3f} ms")
        else:
            log(f"{k:26s} n=0")
    for x in R['notes']:
        log('note:', x)
    out = a.json
    if not out and not a.stdout:
        sess = os.path.basename(os.path.dirname(D))
        os.makedirs(os.path.expanduser('~/franka_ws/latency/e2e_out'), exist_ok=True)
        out = os.path.expanduser(f'~/franka_ws/latency/e2e_out/{sess}_e2e_ctrl.json')
    if out:
        json.dump(R, open(out, 'w'), indent=1)
        log('saved', out)
    if a.stdout:
        json.dump(R, sys.stdout, indent=1)
        print()


if __name__ == '__main__':
    main()
