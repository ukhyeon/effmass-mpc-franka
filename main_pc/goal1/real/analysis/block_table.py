"""block_table.py - rebuild the README blocked-path table (real robot, 2026-12-14) from the robot-side csv alone.
Scene: the robot heads straight for the person's left forearm and its goal lies just in front of the arm, so neither method can reach it.
It goes back and forth: approach n = the leg towards goal index 2n, each followed by a return leg; an approach that cannot reach its
goal ends at the leg timeout (6 s). The person settled before approach 3, so approaches 3-5 are compared.
Waiting gap = the MPC gap from the nearest robot sphere to the person's left forearm surface (0.02 m sphere buffer subtracted) at the
last step of the approach. m_h = the human-side effective mass of the left forearm at that step (reference value of the forearm: 2 kg).
In : data/block_tcp.csv (two runs: effective-mass avoidance with the live person, uniform avoidance replaying that run's person record).
Out: a text table on stdout (and --json <file>).
Usage: python3 block_table.py [--csv data/block_tcp.csv] [--json out.json]"""
import argparse, csv, json, os
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
APPROACHES = (3, 4, 5)    # after the person settled
FOREARM_ISO_KG = 2.0      # forearm reference effective mass (ISO/TS 15066 value used by the MPC)


def read_runs(path):
    """run id -> dict(method, goal_idx (N,), gap (N,), mh (N,))"""
    rows = {}
    for r in csv.DictReader(open(path)):
        rows.setdefault(r["run"], []).append(r)
    return {rid: dict(method=L[0]["method"], goal_idx=np.array([int(r["goal_idx"]) for r in L]),
                      gap=np.array([float(r["left_forearm_gap_m"]) for r in L]), mh=np.array([float(r["left_forearm_mh_kg"]) for r in L]))
            for rid, L in rows.items()}


def approach_end(goal_idx, n):
    """last step of approach n (the first leg towards goal 2n), or None"""
    k = np.nonzero(goal_idx == 2 * n)[0]
    return int(k[-1]) if len(k) and k[-1] < len(goal_idx) - 1 else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--csv", default=os.path.join(HERE, "data", "block_tcp.csv"))
    ap.add_argument("--json", default="")
    a = ap.parse_args()
    runs = read_runs(a.csv); res = {}
    print("%-15s %-8s %8s %14s %16s" % ("run", "method", "approach", "waiting gap cm", "forearm m_h kg"))
    for rid, r in runs.items():
        res[rid] = []
        for n in APPROACHES:
            k = approach_end(r["goal_idx"], n)
            res[rid].append(dict(approach=n, gap_cm=round(100 * r["gap"][k], 1), mh_kg=round(float(r["mh"][k]), 2)))
            print("%-15s %-8s %8d %14.1f %16.2f" % (rid, r["method"], n, res[rid][-1]["gap_cm"], res[rid][-1]["mh_kg"]))
    e, u = res["effmass_live"], res["uniform_replay"]
    eg = [x["gap_cm"] for x in e]; ug = [x["gap_cm"] for x in u]; em = [x["mh_kg"] for x in e]
    print("effmass waiting gap %.1f-%.1f cm, uniform %.1f-%.1f cm, effmass farther at every approach: %s" % (
        min(eg), max(eg), min(ug), max(ug), all(x > y for x, y in zip(eg, ug))))
    print("effmass: left forearm m_h at the waiting place %.1f-%.1f kg (forearm reference %.0f kg)" % (min(em), max(em), FOREARM_ISO_KG))
    if a.json:
        json.dump(res, open(a.json, "w"), indent=1)


if __name__ == "__main__":
    main()
