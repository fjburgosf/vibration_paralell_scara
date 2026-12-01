"""Second simulated review: sensitivity checks on the identification, with the repository code.

A. IMU pre-processing: count samples replaced by the 'bad reading' rule in modelo5b.leer_corrida, split into
   the |a| rule and the calibration rule (cal_sis == 3 & cal_mag == 3, which marks FULLY calibrated samples).
B. If the calibration rule changed any trajectory sample: refit with the corrected rule (|a| only).
C. Exact model: M(q), dM/dq and J3 evaluated on the simulated state instead of the commanded trajectory
   (evaluation with the reported parameters and refit).
D. Constant-inertia baselines: M fixed at postures A, B, C, D, at the time-average over the training runs,
   and an optimised constant M (M11, M12, M22 fitted together with K, B, tau). All refitted on training only.
E. Link inertia: proximal centre of mass at L/2 and rotational inertia of all links scaled by 0.8 and 1.2.
F. Held-out runs split into new kinematic conditions and repetitions of the training conditions.

Outputs: results/review2_sensitivity.json (+ console summary). Runtime: tens of minutes.
Usage  : python scripts/23_review_sensitivity.py [--solo A,C,...]
"""
import copy
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[1]  # carpeta paper1-tecnologicas
ROOT = REPO
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(REPO / "scripts" / "lib"))
os.environ["FF_FIJO"] = "0.5"
import modelo5b as m  # noqa: E402
import identificacion as I  # noqa: E402
import video_real as vr  # noqa: E402
from identificar import ajustar, unpack  # noqa: E402
from scipy import stats  # noqa: E402

OUT = REPO / "results" / "sensibilidad_modelo.json"
REP = json.load(open(REPO / "results" / "identificacion_ff0.5.json", encoding="utf-8"))
P0 = REP["params"]
X0 = [P0[k] for k in I.libres]
ORIG_LEER, ORIG_SIM, ORIG_MASA = m.leer_corrida, m.simular, m.masa
POST = {"A": (75, 280), "B": (170, 220), "C": (75, 200), "D": (0, 150)}
res = json.load(open(OUT, encoding="utf-8")) if OUT.exists() else {}
solo = sys.argv[sys.argv.index("--solo") + 1].split(",") if "--solo" in sys.argv else list("ABCDEF")
T0 = time.time()


def log(*a):
    print("[%5.0f s]" % (time.time() - T0), *a, flush=True)


def save():
    json.dump(res, open(OUT, "w", encoding="utf-8"), indent=1)


def mean_fit(rows):
    return float(np.mean([r["fit"] for r in rows]))


def load(rows):
    return [I.cargar(r) for r in rows]


def paired(a, b):
    a, b = np.array(a), np.array(b)
    d = a - b
    h = stats.t.ppf(0.975, len(d) - 1) * d.std(ddof=1) / math.sqrt(len(d))
    return dict(n=len(d), mean_diff=float(d.mean()), ci95=[float(d.mean() - h), float(d.mean() + h)],
                better=int((d > 0).sum()), wilcoxon_p=float(stats.wilcoxon(a, b).pvalue))


# ---------------------------------------------------------------- A / B. IMU calibration rule
if "A" in solo:
    counts = []
    for r in I.train + I.test:
        d = np.genfromtxt(os.path.join(r["carpeta"], "imu.csv"), delimiter=",", names=True)
        amag = np.sqrt(d["ax"] ** 2 + d["ay"] ** 2 + d["az"] ** 2)
        bad_a = (amag < 2) | (amag > 40)
        bad_c = (d["cal_sis"] == 3) & (d["cal_mag"] == 3)
        counts.append(dict(run=r["nombre"][:19], set="train" if r in I.train else "test", n=int(len(d)),
                           bad_amag=int(bad_a.sum()), bad_cal=int(bad_c.sum()), bad_cal_only=int((bad_c & ~bad_a).sum()),
                           cal_sis_values=sorted(set(int(v) for v in d["cal_sis"])),
                           cal_mag_values=sorted(set(int(v) for v in d["cal_mag"]))))
    res["A_imu_rule"] = counts
    tot = sum(c["bad_cal_only"] for c in counts)
    log("A: samples altered only by the calibration rule:", tot, "| by |a| rule:", sum(c["bad_amag"] for c in counts))
    save()
    if tot > 0 and "B" in solo:
        def leer_fixed(carpeta):
            d = np.genfromtxt(os.path.join(carpeta, "imu.csv"), delimiter=",", names=True)
            c = ORIG_LEER(carpeta)  # recompute gz with the |a| rule only
            gz = d["gz"].astype(float)
            amag = np.sqrt(d["ax"] ** 2 + d["ay"] ** 2 + d["az"] ** 2)
            for i in np.where((amag < 2) | (amag > 40))[0]:
                if i > 0:
                    gz[i] = gz[i - 1]
            c["gz"] = np.radians(gz)
            return c
        m.leer_corrida = leer_fixed
        Dtr, Dte = load(I.train), load(I.test)
        x, _ = ajustar(Dtr, I.libres, I.base, X0, I.esc, I.sel)
        p = unpack(x, I.libres, I.base)
        res["B_fixed_rule"] = dict(params=dict(zip(I.libres, map(float, x))), train_fit=mean_fit(I.evaluar(Dtr, p)),
                                   test_fit=mean_fit(I.evaluar(Dte, p)))
        m.leer_corrida = ORIG_LEER
        log("B:", res["B_fixed_rule"])
        save()

# data with the repository loader, used by the remaining checks
Dtr, Dte = load(I.train), load(I.test)
FIT_REP_TEST = [r["fit"] for r in REP["test"]]


# ---------------------------------------------------------------- C. exact state-dependent M(q), J3(q)
def simular_exacto(c, p, sub=2):
    t = c["t"]
    n = len(t)
    K1, K2, B1, B2 = p["K1"], p["K2"], p["B1"], p["B2"]
    ff, tau = p["ff"], p["tau"]
    td = t - tau
    q1r, q2r = np.interp(td, t, c["q1c"]), np.interp(td, t, c["q2c"])
    v1r, v2r = ff * np.interp(td, t, c["v1c"]), ff * np.interp(td, t, c["v2c"])
    cache = simular_exacto.cache

    def mats(q1, q2):
        key = (round(q1, 4), round(q2, 4))
        if key not in cache:
            cache[key] = m.masa_y_derivadas(*key)
        return cache[key]

    q = np.zeros((n, 2))
    w = np.zeros((n, 2))
    w3 = np.zeros(n)
    x = [q1r[0], q2r[0], 0.0, 0.0]

    def f(x, i, a):
        j = min(i + 1, n - 1)
        r1 = q1r[i] + a * (q1r[j] - q1r[i])
        r2 = q2r[i] + a * (q2r[j] - q2r[i])
        s1 = v1r[i] + a * (v1r[j] - v1r[i])
        s2 = v2r[i] + a * (v2r[j] - v2r[i])
        M, (D1, D2), _ = mats(x[0], x[1])
        w1, w2 = x[2], x[3]
        mdot = D1 * w1 + D2 * w2
        g1 = 0.5 * (w1 * (D1[0, 0] * w1 + D1[0, 1] * w2) + w2 * (D1[1, 0] * w1 + D1[1, 1] * w2))
        g2 = 0.5 * (w1 * (D2[0, 0] * w1 + D2[0, 1] * w2) + w2 * (D2[1, 0] * w1 + D2[1, 1] * w2))
        tau1 = K1 * (r1 - x[0]) + B1 * (s1 - w1) - (mdot[0, 0] * w1 + mdot[0, 1] * w2 - g1)
        tau2 = K2 * (r2 - x[1]) + B2 * (s2 - w2) - (mdot[1, 0] * w1 + mdot[1, 1] * w2 - g2)
        det = M[0, 0] * M[1, 1] - M[0, 1] * M[1, 0]
        return [w1, w2, (M[1, 1] * tau1 - M[0, 1] * tau2) / det, (-M[1, 0] * tau1 + M[0, 0] * tau2) / det]

    for i in range(n):
        q[i] = x[0], x[1]
        w[i] = x[2], x[3]
        w3[i] = mats(x[0], x[1])[2] @ w[i]
        if i == n - 1:
            break
        h = (t[i + 1] - t[i]) / sub
        for s in range(sub):
            a0, da = s / sub, 1.0 / sub
            k1 = f(x, i, a0)
            k2 = f([x[k] + 0.5 * h * k1[k] for k in range(4)], i, a0 + 0.5 * da)
            k3 = f([x[k] + 0.5 * h * k2[k] for k in range(4)], i, a0 + 0.5 * da)
            k4 = f([x[k] + h * k3[k] for k in range(4)], i, a0 + da)
            x = [x[k] + h / 6 * (k1[k] + 2 * k2[k] + 2 * k3[k] + k4[k]) for k in range(4)]
    return q, w, w3


simular_exacto.cache = {}

if "C" in solo:
    m.simular = simular_exacto
    ev_tr, ev_te = I.evaluar(Dtr, P0), I.evaluar(Dte, P0)
    # joint deviation from the command (justifies or not the commanded-trajectory approximation)
    devs = []
    for c in Dte:
        qq, _, _ = simular_exacto(c, P0)
        qr = np.column_stack([np.interp(c["t"] - P0["tau"], c["t"], c["q1c"]), np.interp(c["t"] - P0["tau"], c["t"], c["q2c"])])
        devs.append(float(np.degrees(np.max(np.abs(qq - qr)))))
    log("C: exact model with reported params: train %.2f test %.2f (reported %.2f / %.2f); max |q - q_c(t-tau)| %.2f deg"
        % (mean_fit(ev_tr), mean_fit(ev_te), mean_fit(REP["train"]), mean_fit(REP["test"]), max(devs)))
    x, _ = ajustar(Dtr, I.libres, I.base, X0, I.esc, I.sel)
    p = unpack(x, I.libres, I.base)
    ev_te2 = I.evaluar(Dte, p)
    res["C_exact_model"] = dict(test_fit_reported_params=mean_fit(ev_te), train_fit_reported_params=mean_fit(ev_tr),
                                max_joint_dev_deg=max(devs), median_max_joint_dev_deg=float(np.median(devs)),
                                refit_params=dict(zip(I.libres, map(float, x))), refit_train_fit=mean_fit(I.evaluar(Dtr, p)),
                                refit_test_fit=mean_fit(ev_te2),
                                refit_test_fits=[r["fit"] for r in ev_te2])
    m.simular = ORIG_SIM
    log("C: refit exact model:", {k: round(v, 4) for k, v in res["C_exact_model"]["refit_params"].items()},
        "test %.2f" % res["C_exact_model"]["refit_test_fit"])
    save()

# ---------------------------------------------------------------- D. constant-inertia baselines
if "D" in solo:
    base_c = {}
    for k, (x_, y_) in POST.items():
        base_c[k] = m.masa(*vr.ik(x_ / 1000, y_ / 1000))[0]
    base_c["mean_train"] = np.mean(np.concatenate([c["M"] for c in Dtr]), axis=0)
    D = {}
    for k, Mc in base_c.items():
        tr = [I.const_inercia(c, Mc) for c in Dtr]
        te = [I.const_inercia(c, Mc) for c in Dte]
        x, _ = ajustar(tr, I.libres, I.base, X0, I.esc, I.sel)
        p = unpack(x, I.libres, I.base)
        fte = [r["fit"] for r in I.evaluar(te, p)]
        D[k] = dict(M=Mc.tolist(), params=dict(zip(I.libres, map(float, x))), train_fit=mean_fit(I.evaluar(tr, p)),
                    test_fit=float(np.mean(fte)), vs_Mq=paired(FIT_REP_TEST, fte))
        log("D: constant M at %-10s test %.2f | M(q) - const = %.2f (CI %.2f to %.2f), better %d/20"
            % (k, D[k]["test_fit"], D[k]["vs_Mq"]["mean_diff"], *D[k]["vs_Mq"]["ci95"], D[k]["vs_Mq"]["better"]))
        res["D_constant_baselines"] = D
        save()
    # optimised constant M: entries fitted with K, B, tau (training runs only)
    M0 = base_c["mean_train"]
    OFF = 0.05  # keeps the off-diagonal parameter positive for the optimiser

    def sim_constM(c, p):
        Mc = np.array([[p["M11"], p["M12s"] - OFF], [p["M12s"] - OFF, p["M22"]]])
        return ORIG_SIM(I.const_inercia(c, Mc), p)
    m.simular = sim_constM
    lib = I.libres + ["M11", "M12s", "M22"]
    x0 = X0 + [M0[0, 0], M0[0, 1] + OFF, M0[1, 1]]
    esc = list(I.esc) + [0.3 * M0[0, 0], 0.3 * abs(M0[0, 1]) + 1e-4, 0.3 * M0[1, 1]]
    x, _ = ajustar(Dtr, lib, I.base, x0, esc, I.sel)
    p = unpack(x, lib, I.base)
    fte = [r["fit"] for r in I.evaluar(Dte, p)]
    D["optimised"] = dict(M=[[p["M11"], p["M12s"] - OFF], [p["M12s"] - OFF, p["M22"]]], params={k: float(v) for k, v in p.items()},
                          train_fit=mean_fit(I.evaluar(Dtr, p)), test_fit=float(np.mean(fte)), vs_Mq=paired(FIT_REP_TEST, fte))
    m.simular = ORIG_SIM
    log("D: optimised constant M test %.2f | M(q) - const = %.2f, better %d/20"
        % (D["optimised"]["test_fit"], D["optimised"]["vs_Mq"]["mean_diff"], D["optimised"]["vs_Mq"]["better"]))
    res["D_constant_baselines"] = D
    save()

# ---------------------------------------------------------------- E. link centre of mass / inertia
if "E" in solo:
    import modos as MO
    E = {}
    for name, cm_prox, scale in (("com_prox_L2", 0.060, 1.0), ("inertia_x0.8", 0.045, 0.8), ("inertia_x1.2", 0.045, 1.2)):
        m.CM["prox"] = cm_prox

        def masa_var(t1, t2, s=scale):
            Jc, Ja = m.jacobianos(t1, t2)
            mm = [m.MASAS["prox"], m.MASAS["prox"], m.MASAS["dist"], m.MASAS["dist"], m.MASAS["efector"]]
            L = [m.GEOM["L1"], m.GEOM["L4"], m.GEOM["L2"], m.GEOM["L3"], 0.0]
            M = np.diag([m.J_ROTOR, m.J_ROTOR])
            for i in range(5):
                Jv = Jc[2 * i:2 * i + 2]
                M = M + mm[i] * (Jv.T @ Jv) + s * (mm[i] * L[i] ** 2 / 12.0) * np.outer(Ja[i], Ja[i])
            return M, Ja[3].copy()
        m.masa = masa_var
        tr, te = load(I.train), load(I.test)
        x, _ = ajustar(tr, I.libres, I.base, X0, I.esc, I.sel)
        p = unpack(x, I.libres, I.base)
        modes = {}
        for k, (x_, y_) in POST.items():
            md, rel = MO.modos(x_, y_, p["K1"], p["K2"], p["B1"], p["B2"])
            modes[k] = dict(gyro_dominant_fn=max(md, key=lambda d: d["vis_gz"])["fn"], inertia_ratio=rel)
        E[name] = dict(params=dict(zip(I.libres, map(float, x))), train_fit=mean_fit(I.evaluar(tr, p)),
                       test_fit=mean_fit(I.evaluar(te, p)), modes=modes)
        log("E: %-13s test %.2f params %s" % (name, E[name]["test_fit"], {k: round(v, 4) for k, v in E[name]["params"].items()}))
        m.masa, m.CM["prox"] = ORIG_MASA, 0.045
        res["E_link_inertia"] = E
        save()

# ---------------------------------------------------------------- F. held-out subsets
if "F" in solo:
    TRAIN_CONDS = {"C100/1000", "C200/2000"}
    a = REP["test"]
    b = REP["test_const"]
    F = {}
    for name, keep in (("new_conditions", lambda r: r["tray"] not in TRAIN_CONDS), ("repeats_of_training_conditions", lambda r: r["tray"] in TRAIN_CONDS)):
        idx = [i for i, r in enumerate(a) if keep(r)]
        F[name] = dict(conditions=sorted({a[i]["tray"] for i in idx}), Mq_fit=float(np.mean([a[i]["fit"] for i in idx])),
                       const_fit=float(np.mean([b[i]["fit"] for i in idx])),
                       paired=paired([a[i]["fit"] for i in idx], [b[i]["fit"] for i in idx]) if len(idx) > 2 else None)
        log("F:", name, F[name])
    res["F_heldout_subsets"] = F
    save()
log("done")
