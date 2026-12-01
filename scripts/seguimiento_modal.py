"""Dictamen M1: modal tracking of the gyroscope free responses of the DOE runs.

For every arrival at P (same windows as the repository's imu_libre.excitacion, starting at the
peak of |gz|), the free response is fitted with
  (a) one damped mode + offset   (5 parameters), as in the manuscript, and
  (b) two damped modes + offset  (9 parameters), initialised from a matrix-pencil estimate.
Model choice uses BIC. For (b) the frequency, damping and amplitude share of each mode are kept,
so that the dominant and secondary components can be followed across postures and levels.

Inputs : data/raw and the repository modules
Outputs: results/seguimiento_modal_llegadas.csv, results/seguimiento_modal_celdas.csv
Usage  : python scripts/20_modal_tracking.py
"""
import csv
import sys
import warnings
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares

warnings.filterwarnings("ignore")
REPO = Path(__file__).resolve().parents[1]  # carpeta paper1-tecnologicas
ROOT = REPO
sys.path.insert(0, str(REPO / "scripts"))
import imu_libre as L  # noqa: E402
from indice import indice  # noqa: E402

OUT = REPO / "results"
OUT.mkdir(exist_ok=True)


def windows(d):
    """Free-response windows after each arrival at P (same segmentation as imu_libre.excitacion)."""
    imu, tel, info = L.leer(d)
    t, gz = imu["t_s"], imu["gz"]
    P = np.array(info["referencia_mm"][0])
    pos = np.column_stack([tel["x_mm"], tel["y_mm"]])
    tt = tel["t_s"]
    quieto = np.r_[False, np.hypot(*np.diff(pos, axis=0).T) < 0.05]
    out, i = [], 1  # (ta, tw, g)
    while i < len(tt):
        if quieto[i] and not quieto[i - 1]:
            j = i
            while j + 1 < len(tt) and quieto[j + 1]:
                j += 1
            ta = tt[i - 1]
            tb = tt[j] if j + 1 < len(tt) else t[-1]
            if np.hypot(*(pos[i] - P)) < 0.6:
                w = (t >= ta) & (t <= min(tb, ta + 1.95))
                if w.sum() > 30:
                    out.append((ta, t[w] - ta, gz[w]))
            i = j + 1
        else:
            i += 1
    # last arrival: telemetry stops at arrival while the IMU keeps logging ~2.4 s
    if len(tt) > 2 and np.hypot(*(pos[-1] - P)) < 0.6 and (not out or abs(out[-1][0] - tt[-1]) > 0.5):
        ta = tt[-1]
        w = (t >= ta) & (t <= ta + 1.95)
        if w.sum() > 30:
            out.append((ta, t[w] - ta, gz[w]))
    res = []
    for _, tw, g in out:
        kp = int(np.argmax(np.abs(g)))
        res.append((tw[kp:] - tw[kp], g[kp:]))
    return res


def damped(t, p, nm):
    y = np.full_like(t, p[-1])
    for m in range(nm):
        A, s, w, ph = p[4 * m:4 * m + 4]
        y = y + A * np.exp(-s * t) * np.cos(w * t + ph)
    return y


def pencil(y, dt, order):
    """Matrix-pencil pole estimate (order = number of complex exponentials)."""
    n = len(y)
    Lp = n // 3
    Y = np.array([y[i:i + Lp + 1] for i in range(n - Lp)])
    U, S, Vh = np.linalg.svd(Y, full_matrices=False)
    V = Vh[:order].conj().T
    V1, V2 = V[:-1], V[1:]
    z = np.linalg.eigvals(np.linalg.pinv(V1) @ V2)
    s = np.log(z) / dt
    return s


def fit(t, g, nm, p0):
    lo, hi = [], []
    for _ in range(nm):
        lo += [-np.inf, 0.0, 2 * np.pi * 0.8, -np.inf]
        hi += [np.inf, 60.0, 2 * np.pi * 9.0, np.inf]
    lo += [-np.inf]
    hi += [np.inf]
    p0 = np.clip(p0, np.array(lo) + 1e-9, np.array(hi) - 1e-9)
    r = least_squares(lambda p: damped(t, p, nm) - g, p0, bounds=(lo, hi), max_nfev=20000)
    rss = float(np.sum(r.fun ** 2))
    n, k = len(t), len(p0)
    bic = n * np.log(rss / n) + k * np.log(n)
    R2 = 1 - rss / float(np.sum((g - g.mean()) ** 2))
    return r.x, bic, R2


def one_mode(t, g):
    gg = g - np.mean(g[-20:])
    F = np.abs(np.fft.rfft(gg * np.hanning(len(gg)), 4096))
    fr = np.fft.rfftfreq(4096, np.median(np.diff(t)))
    k = (fr > 1.2) & (fr < 8)
    f0 = fr[k][np.argmax(F[k])]
    best = None
    for ph in (0, np.pi / 2, np.pi, 3 * np.pi / 2):
        p, bic, R2 = fit(t, g, 1, np.array([np.max(np.abs(gg)), 3.0, 2 * np.pi * f0, ph, np.mean(g[-20:])]))
        if best is None or bic < best[1]:
            best = (p, bic, R2)
    return best


def two_mode(t, g, p1):
    dt = float(np.median(np.diff(t)))
    gg = g - np.mean(g[-20:])
    cands = []
    try:
        s = pencil(gg, dt, 4)
        s = s[(s.imag > 2 * np.pi * 0.8) & (s.imag < 2 * np.pi * 9)]
        cands = sorted(s, key=lambda z: z.imag)
    except Exception:
        pass
    w1, s1 = p1[2], p1[1]
    seeds = []
    if len(cands) >= 2:
        seeds.append([(-cands[0].real, cands[0].imag), (-cands[1].real, cands[1].imag)])
    for ratio in (0.6, 0.75, 1.3, 1.6):  # secondary mode below or above the single-mode estimate
        seeds.append([(s1, w1), (s1, w1 * ratio)])
    best = None
    A0 = np.max(np.abs(gg))
    for seed in seeds:
        for ph2 in (0, np.pi / 2, np.pi, 3 * np.pi / 2):
            p0 = []
            for m, (sg, wd) in enumerate(seed):
                p0 += [A0 * (1.0 if m == 0 else 0.3), max(abs(sg), 0.5), wd, p1[3] if m == 0 else ph2]
            p0 += [np.mean(g[-20:])]
            try:
                p, bic, R2 = fit(t, g, 2, np.array(p0, float))
            except Exception:
                continue
            if best is None or bic < best[1]:
                best = (p, bic, R2)
    return best


def summarise(p):
    """Return modes sorted by amplitude share of the response energy proxy (A^2/(2 sigma))."""
    modes = []
    for m in range(2):
        A, s, w, ph = p[4 * m:4 * m + 4]
        wn = np.hypot(s, w)
        energy = A ** 2 / (2 * max(s, 1e-3))
        modes.append(dict(fn=wn / 2 / np.pi, zeta=s / wn, A=abs(A), E=energy))
    tot = sum(m["E"] for m in modes)
    for m in modes:
        m["share"] = m["E"] / tot
    return sorted(modes, key=lambda m: -m["share"])


def main():
    R = [r for r in indice() if r["tipo"] == "excitacion" and r["valida"] and r["postura"] in "ABCD" and r["replica"]]
    rows = []
    for r in R:
        for k, (t, g) in enumerate(windows(r["carpeta"])):
            if len(t) < 40:
                continue
            p1, bic1, R21 = one_mode(t, g)
            if R21 < 0.85:
                continue
            best2 = two_mode(t, g, p1)
            if best2 is None:
                continue
            p2, bic2, R22 = best2
            md = summarise(p2)
            fn1 = np.hypot(p1[1], p1[2]) / 2 / np.pi
            rows.append(dict(run=r["nombre"], posture=r["postura"], level=r["nivel"], session=r["sesion"],
                             replicate=r["replica"], arrival=k, n=len(t), pk_dps=float(np.max(np.abs(g))),
                             fn_1mode=fn1, zeta_1mode=p1[1] / np.hypot(p1[1], p1[2]), R2_1mode=R21, bic_1mode=bic1,
                             R2_2mode=R22, bic_2mode=bic2, dbic=bic1 - bic2,
                             fn_dom=md[0]["fn"], zeta_dom=md[0]["zeta"], share_dom=md[0]["share"],
                             fn_sec=md[1]["fn"], zeta_sec=md[1]["zeta"], share_sec=md[1]["share"]))
    keys = list(rows[0].keys())
    with open(OUT / "seguimiento_modal_llegadas.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, keys)
        w.writeheader()
        w.writerows(rows)

    # cell summary: medians over arrivals (run medians would be similar; arrivals shown for detail)
    cells = []
    for p in "ABCD":
        for l in ("L1", "L2", "L3"):
            sub = [x for x in rows if x["posture"] == p and x["level"] == l]
            runs = sorted({x["run"] for x in sub})
            # run-level medians first (experimental unit = run), then median over runs
            def runmed(key):
                return float(np.median([np.median([x[key] for x in sub if x["run"] == u]) for u in runs]))
            frac2 = float(np.mean([x["dbic"] > 10 for x in sub]))
            cells.append(dict(posture=p, level=l, runs=len(runs), arrivals=len(sub),
                              fn_1mode=runmed("fn_1mode"), frac_bic_prefers_2modes=frac2,
                              fn_dom=runmed("fn_dom"), share_dom=runmed("share_dom"),
                              fn_sec=runmed("fn_sec"), share_sec=runmed("share_sec"),
                              pk_dps=runmed("pk_dps")))
    with open(OUT / "seguimiento_modal_celdas.csv", "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, list(cells[0].keys()))
        w.writeheader()
        w.writerows(cells)
    print("arrivals:", len(rows))
    print("posture level runs  fn1   2modes(dBIC>10)  fn_dom share   fn_sec share   peak gz")
    for c in cells:
        print("  %s  %s  %d  %.2f  %4.0f %%   %.2f  %.2f   %.2f  %.2f   %.0f" % (
            c["posture"], c["level"], c["runs"], c["fn_1mode"], 100 * c["frac_bic_prefers_2modes"],
            c["fn_dom"], c["share_dom"], c["fn_sec"], c["share_sec"], c["pk_dps"]))


if __name__ == "__main__":
    main()
