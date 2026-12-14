"""set_table.py - rebuild the README comparison tables of the real-robot sets from the robot TCP csv alone.
A set = one effective-mass run with the live person, uniform runs that replay that run's person record, and one no-human run
(set 1 on 2026-12-11, sets 2 and 3 on 2026-12-14). Each set is judged against its own no-human run.
Role: per lap of each run, the detour (how far the TCP moved away from the person, relative to the no-human path of the same lap), the
minimum gap the MPC saw, arrival and pass time; then the effmass / uniform mean +- sample std over the laps that are compared, and the
number of goal arrivals in the 20 s run; one table per set and one over all sets (laps pooled).
In : data/real_sets_tcp.csv (set, run, robot TCP in the robot base frame, goal index, MPC gap; no human data) and ../scenes/scene_main_1.json
     (detour direction u, pass window t / c, goal B).
Out: a text table on stdout (and --json <file>).
Why: the README numbers can be checked without the raw records, the person's recording or a GPU.
Definitions (the same functions as the original analysis):
  lap 1 = from the MPC start (home) through via V to goal B; lap n >= 2 = from leaving goal A (the switch back to goal 1) through V to B.
  The B -> A legs are not measured. A lap is arrived when the run switches away from B within 6 cm of the scene's B point.
  detour = metrics_core.bulge_height: largest distance from the lap path to the mean no-human path of the same lap, over path points
           whose offset direction lies within 60 deg of u.
  min gap = smallest MPC gap d of the lap (robot collision spheres to the person's capsules, 2 cm sphere buffer included).
  compared laps = laps >= 2 that arrived (lap 1 starts from home, not from A).
Usage: python3 set_table.py [--csv data/real_sets_tcp.csv] [--scene ../scenes/scene_main_1.json] [--json out.json]"""
import argparse, csv, json, os
import numpy as np

import metrics_core as MC

HERE = os.path.dirname(os.path.abspath(__file__))
DT = 1.0 / 60.0           # MPC step (s)
ARRIVE_TOL = 0.06         # lap arrival: switch away from B within this distance of the scene's B point (m)


def read_runs(path):
    """(set, run id) -> dict(set, method, person, goal_idx (N,), tcp (N,3), gap (N,) with nan where no person was near)"""
    rows = {}
    for r in csv.DictReader(open(path)):
        rows.setdefault((r.get("set", "1"), r["run"]), []).append(r)
    runs = {}
    for rid, L in rows.items():
        runs[rid] = dict(set=rid[0], method=L[0]["method"], person=L[0]["person"], goal_idx=np.array([int(r["goal_idx"]) for r in L]),
                         tcp=np.array([[float(r["tcp_x"]), float(r["tcp_y"]), float(r["tcp_z"])] for r in L]),
                         gap=np.array([float(r["gap_m"]) if r["gap_m"] else np.nan for r in L]))
    return runs


def lap_span(run, scene, n):
    """(k0, k_end, arrived) of lap n (1 = first) or None when the run has fewer laps"""
    gi = run["goal_idx"]; last = len(scene["goals_wxyz"]) - 1; B = np.array(scene["tcp_B"], float)
    starts = [0] + [k for k in range(1, len(gi)) if gi[k] == 1 and gi[k - 1] != 1]
    if len(starts) < n:
        return None
    k0 = starts[n - 1]
    leave_B = [k for k in range(k0 + 1, len(gi)) if gi[k] != gi[k - 1] and gi[k - 1] == last]
    k = leave_B[0] if leave_B else len(gi) - 1
    return k0, k, bool(leave_B) and k < len(gi) - 2 and float(np.linalg.norm(run["tcp"][k] - B)) <= ARRIVE_TOL


def judge_lap(run, scene, n, base):
    """lap measures; base = mean no-human path of the same lap (None: arrival and path only)"""
    span = lap_span(run, scene, n)
    if span is None:
        return None, None
    k0, k_end, arrived = span; leg = run["tcp"][k0:k_end + 1]; t = np.arange(len(leg)) * DT
    m = dict(lap=n, t0_s=round(k0 * DT, 3), arrive=arrived, pass_s=round(float(t[-1]), 3), stop=bool(MC.stopped(t, leg, len(leg) - 1)[0]))
    if base is not None:
        u = np.array(scene["night"]["u"], float); h, _ = MC.bulge_height(leg, base, u)
        m.update(detour_cm=round(100 * h, 2), min_gap_cm=round(100 * float(np.nanmin(run["gap"][k0:k_end + 1])), 2),
                 one_arc=bool(MC.one_arc(leg, base, u)[0]))
    return m, leg


def n_laps(run):
    gi = run["goal_idx"]
    return 1 + sum(1 for k in range(1, len(gi)) if gi[k] == 1 and gi[k - 1] != 1)


def mean_std(x):
    x = np.array(x, float)
    return round(float(x.mean()), 3), round(float(x.std(ddof=1)), 3) if len(x) > 1 else 0.0   # 3 decimals: printed once at 1


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=os.path.join(HERE, "data", "real_sets_tcp.csv"))
    ap.add_argument("--scene", default=os.path.join(HERE, "..", "scenes", "scene_main_1.json"))
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    scene = json.load(open(a.scene)); runs = read_runs(a.csv); laps = []
    for st in sorted({r["set"] for r in runs.values()}):   # each set against its own no-human run
        set_runs = {rid: r for rid, r in runs.items() if r["set"] == st}; base_runs = [r for r in set_runs.values() if r["person"] == "none"]
        for n in range(1, max(n_laps(r) for r in set_runs.values()) + 1):
            legs = [leg for m, leg in (judge_lap(r, scene, n, None) for r in base_runs) if m and m["arrive"]]
            if not legs:
                continue
            base = MC.polyline_mean(legs)
            for rid, r in set_runs.items():
                m, _ = judge_lap(r, scene, n, base)
                if m:
                    laps.append(dict(set=st, run=rid[1], method=r["method"], person=r["person"], **m))
    print("%-3s %-17s %-8s %-7s %3s %7s %6s %8s %9s %8s %5s" % ("set", "run", "method", "person", "lap", "t0 s", "arrive", "pass s", "detour cm", "gap cm", "arc"))
    for L in laps:
        print("%-3s %-17s %-8s %-7s %3d %7.2f %6s %8.2f %9.2f %8.1f %5s" % (L["set"], L["run"], L["method"], L["person"], L["lap"], L["t0_s"], L["arrive"],
                                                                           L["pass_s"], L["detour_cm"], L["min_gap_cm"], L["one_arc"]))
    summary = {}
    for st in sorted({r["set"] for r in runs.values()}) + ["all"]:
        print("\n%s" % ("all sets (laps pooled)" if st == "all" else "set %s" % st)); summary[st] = {}
        for label, pick in (("effmass", lambda L: L["method"] == "effmass"),
                            ("uniform", lambda L: L["method"] == "uniform" and L["person"] != "none"),
                            ("no_human", lambda L: L["person"] == "none")):
            sel = [L for L in laps if pick(L) and L["lap"] >= 2 and L["arrive"] and st in ("all", L["set"])]
            arrivals = {"%s/%s" % rid: int(np.sum(np.diff(r["goal_idx"]) != 0)) for rid, r in runs.items()
                        if pick(dict(method=r["method"], person=r["person"])) and st in ("all", r["set"])}
            s = dict(n_laps=len(sel), detour_cm=mean_std([L["detour_cm"] for L in sel]), min_gap_cm=mean_std([L["min_gap_cm"] for L in sel]),
                     pass_s=mean_std([L["pass_s"] for L in sel]), arrivals_20s=arrivals)
            summary[st][label] = s
            print("%-9s laps %2d | detour %.1f +- %.1f cm | min gap %.1f +- %.1f cm | pass %.2f +- %.2f s | arrivals in 20 s %s" % (
                label, s["n_laps"], *s["detour_cm"], *s["min_gap_cm"], *s["pass_s"], " ".join(str(v) for v in arrivals.values())))
        e = [L for L in laps if L["method"] == "effmass" and L["lap"] >= 2 and L["arrive"] and st in ("all", L["set"])]
        u = [L for L in laps if L["method"] == "uniform" and L["person"] != "none" and L["lap"] >= 2 and L["arrive"] and st in ("all", L["set"])]
        summary[st]["no_overlap"] = dict(detour=min(L["detour_cm"] for L in e) > max(L["detour_cm"] for L in u),
                                         min_gap=min(L["min_gap_cm"] for L in e) > max(L["min_gap_cm"] for L in u))
        print("no overlap (every effmass lap above every uniform lap): detour %s, min gap %s" % (summary[st]["no_overlap"]["detour"], summary[st]["no_overlap"]["min_gap"]))
    d = summary["all"]["effmass"]["detour_cm"][0] - summary["all"]["uniform"]["detour_cm"][0]
    g = summary["all"]["effmass"]["min_gap_cm"][0] - summary["all"]["uniform"]["min_gap_cm"][0]
    print("all sets, effmass - uniform: detour %+.1f cm, min gap %+.1f cm" % (d, g))
    if a.json:
        json.dump(dict(laps=laps, summary=summary), open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
