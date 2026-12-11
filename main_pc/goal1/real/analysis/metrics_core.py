# Design memo (public repo, 2026-12)
# Role: path-shape metrics (detour height along u, one-arc test, return to the no-person path, stop test), numpy only.
# In/out: TCP path arrays (+ times) and the no-person polyline -> numbers; no file I/O.
# Why: one definition, copied unchanged from the analysis that made the README table (set_table.py imports it).
"""metrics_core.py - path-shape metrics of the main demo (written 2026-12-08), pure numpy, no file I/O.
Role: given a run's TCP path (and times) and the no-human path (polyline), compute
  bulge height (max distance to the no-human polyline over points whose offset direction is within 60 deg of u),
  one-arc test (signed offset along u rises once and falls; > 2 cm repeated rise/fall = tremor -> not one arc),
  re-attach test (after the bulge point, before arrival, >= 5 cm of TCP travel within 2 cm of the no-human path),
  stop test (before arrival, TCP speed < 1 cm/s for > 0.5 s, counted after the TCP first moved),
  path deviation of the no-human path from its start-goal line, and the difference between two no-human paths.
Inputs: numpy arrays in metres / seconds. Output: plain dicts / floats.
Why separate: the file-reading analysis and its self test (synthetic paths) share exactly these functions."""
import numpy as np

ANGLE_DEG = 60.0          # bulge: offset direction within this angle of u
TREMOR_M = 0.02           # one arc: a second rise/fall larger than this = tremor
REATTACH_D_M = 0.02       # re-attach: within this distance of the no-human path
REATTACH_LEN_M = 0.05     # ... for at least this much TCP travel
STOP_V = 0.01             # stop: TCP speed below this (m/s)
STOP_T = 0.5              # ... for longer than this (s)
RESAMPLE_M = 0.005        # arc-length resampling step for the one-arc test
SMOOTH_M = 0.02           # moving-average window (arc length) for the one-arc test


def closest_on_polyline(p, poly):
    """Closest point on polyline poly (M,3) to each point of p (N,3). Returns (q (N,3), s_along (N,) arc length of q)."""
    a = poly[:-1]; b = poly[1:]; ab = b - a; L2 = np.maximum((ab * ab).sum(1), 1e-12)
    seglen = np.sqrt((ab * ab).sum(1)); cum = np.concatenate([[0.0], np.cumsum(seglen)])
    t = np.clip(((p[:, None, :] - a[None]) * ab[None]).sum(2) / L2[None], 0.0, 1.0)      # (N, M-1)
    q = a[None] + t[..., None] * ab[None]
    d2 = ((p[:, None, :] - q) ** 2).sum(2); k = d2.argmin(1); i = np.arange(len(p))
    return q[i, k], cum[k] + t[i, k] * seglen[k]


def offsets(path, base, u):
    """Per path point: distance to base polyline, unit offset direction, signed offset along u."""
    q, _ = closest_on_polyline(path, base); v = path - q; d = np.linalg.norm(v, axis=1)
    dirn = v / np.maximum(d, 1e-9)[:, None]
    return d, dirn, v @ (u / np.linalg.norm(u))


def bulge_height(path, base, u):
    """Max distance to the no-human polyline over points whose offset is within ANGLE_DEG of u. Returns (height m, index or -1)."""
    d, dirn, _ = offsets(path, base, u)
    ok = (dirn @ (u / np.linalg.norm(u)) >= np.cos(np.radians(ANGLE_DEG))) & (d > 1e-6)
    if not ok.any():
        return 0.0, -1
    dd = np.where(ok, d, -1.0); k = int(dd.argmax())
    return float(d[k]), k


def _arclen(path):
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))])


def _prominent_peaks(x, thr):
    """Indices of local maxima of x whose prominence (drop to the higher of the two side minima) exceeds thr."""
    peaks = []
    for i in range(1, len(x) - 1):
        if x[i] >= x[i - 1] and x[i] > x[i + 1]:
            left = x[:i + 1].min() if i > 0 else x[i]
            right = x[i:].min()
            # prominence relative to the minima up to the nearest higher peak on each side
            jl = i - 1
            while jl >= 0 and x[jl] <= x[i]:
                jl -= 1
            jr = i + 1
            while jr < len(x) and x[jr] <= x[i]:
                jr += 1
            left = x[jl + 1:i + 1].min(); right = x[i:jr].min()
            if x[i] - max(left, right) > thr:
                peaks.append(i)
    return peaks


def one_arc(path, base, u):
    """True when the signed offset along u (smoothed over SMOOTH_M of arc length) has at most one rise/fall larger than TREMOR_M
    in either sign. Returns (ok, n_up_peaks, n_down_peaks)."""
    s = _arclen(path)
    if s[-1] < 2 * RESAMPLE_M:
        return True, 0, 0
    _, _, e = offsets(path, base, u)
    g = np.arange(0.0, s[-1], RESAMPLE_M); e = np.interp(g, s, e)
    w = max(1, int(round(SMOOTH_M / RESAMPLE_M))); k = np.ones(w) / w
    e = np.convolve(np.pad(e, (w // 2, w - 1 - w // 2), mode="edge"), k, mode="valid")
    ep = np.concatenate([[0.0], e, [0.0]])           # the path starts and ends on the no-human path
    up = _prominent_peaks(ep, TREMOR_M); dn = _prominent_peaks(-ep, TREMOR_M)
    return (len(up) <= 1 and len(dn) == 0) or (len(up) == 0 and len(dn) <= 1), len(up), len(dn)


def reattach(path, base, k_bulge, k_arrive):
    """True if after index k_bulge and before k_arrive there is a stretch within REATTACH_D_M of base lasting >= REATTACH_LEN_M of TCP travel."""
    if k_bulge < 0:
        return False
    d, _, _ = offsets(path, base, np.array([1.0, 0, 0])); s = _arclen(path); run0 = None
    for i in range(k_bulge, min(k_arrive, len(path) - 1) + 1):
        if d[i] < REATTACH_D_M:
            run0 = s[i] if run0 is None else run0
            if s[i] - run0 >= REATTACH_LEN_M:
                return True
        else:
            run0 = None
    return False


def stopped(t, path, k_arrive):
    """True if, after the TCP first exceeded STOP_V and before k_arrive, the speed stays < STOP_V for > STOP_T. Returns (bool, longest s)."""
    v = np.linalg.norm(np.diff(path, axis=0), axis=1) / np.maximum(np.diff(t), 1e-6)
    moving = np.nonzero(v >= STOP_V)[0]
    if len(moving) == 0:
        return True, float(t[-1] - t[0])
    i0 = moving[0]; i1 = min(k_arrive, len(v)); longest = 0.0; ts = None
    for i in range(i0, i1):
        if v[i] < STOP_V:
            ts = t[i] if ts is None else ts; longest = max(longest, t[i + 1] - ts)
        else:
            ts = None
    return longest > STOP_T, float(longest)


def line_deviation(path, a, b):
    """Max distance of path points to the segment a-b (no-human path vs the planned straight line)."""
    q, _ = closest_on_polyline(path, np.stack([a, b])); return float(np.linalg.norm(path - q, axis=1).max())


def polyline_mean(paths, n=400):
    """Average of several no-human paths, each resampled to n points by normalised arc length."""
    out = []
    for p in paths:
        s = _arclen(p); g = np.linspace(0, s[-1], n)
        out.append(np.stack([np.interp(g, s, p[:, j]) for j in range(3)], 1))
    return np.mean(out, axis=0)


def polyline_diff(p1, p2):
    """Max distance from points of p1 to polyline p2 and back (symmetric Hausdorff-like)."""
    a, _ = closest_on_polyline(p1, p2); b, _ = closest_on_polyline(p2, p1)
    return float(max(np.linalg.norm(p1 - a, axis=1).max(), np.linalg.norm(p2 - b, axis=1).max()))
