"""Dictamen M4: assumption checks for the DOE ANOVA (log f_n and zeta).

Uses the run-level table of the repository (results/imu_corridas.csv, one row per run) and the
executed order within each session (data/runs.csv). Reproduces the type III ANOVA of doe.py and adds:
  - Shapiro-Wilk test of the residuals of the full model;
  - Brown-Forsythe (median-centred Levene) test of equal variance across the 12 cells;
  - executed order within the session added as a covariate (F test of its coefficient);
  - a weighted least-squares refit with weights 1/(cell variance), as a check against heteroscedasticity;
  - a rank-transform ANOVA;
  - HC3 heteroscedasticity-consistent Wald F tests and Freedman-Lane permutation tests (10000 permutations).
Outputs: results/estadistica_robusta.csv
Usage  : python scripts/21_anova_diagnostics.py
"""
import csv
import itertools
from pathlib import Path

import numpy as np
from scipy import stats

REPO = Path(__file__).resolve().parents[1]  # carpeta paper1-tecnologicas
ROOT = REPO
OUT = REPO / "results"
OUT.mkdir(exist_ok=True)

POS, NIV = "ABCD", ["L1", "L2", "L3"]


def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return np.nan


def load():
    runs = {r["run_id"]: r for r in csv.DictReader(open(REPO / "data" / "runs.csv", encoding="utf-8"))}
    R = list(csv.DictReader(open(REPO / "results" / "imu_corridas.csv", encoding="utf-8")))
    doe = [r for r in R if r["tipo"] == "excitacion" and r["valida"] == "True" and r["postura"] in POS and r["replica"]]
    for r in doe:
        rid = r["nombre"][:19]
        r["order"] = f(runs[rid]["order_in_session"]) if rid in runs else np.nan
    return doe


def design(rows, extra=None):
    def eff(key, levels):
        return np.array([[1.0 if r[key] == lv else (-1.0 if r[key] == levels[0] else 0.0) for lv in levels[1:]]
                         for r in rows])
    Dp, Dl, Ds = eff("postura", list(POS)), eff("nivel", NIV), eff("sesion", ["S2", "S3"])
    Dpl = np.hstack([Dp[:, [i]] * Dl[:, [j]] for i in range(Dp.shape[1]) for j in range(Dl.shape[1])])
    blocks = {"session": Ds, "posture": Dp, "level": Dl, "posture x level": Dpl}
    if extra is not None:
        blocks["order"] = extra
    return blocks


def anova(y, blocks, w=None):
    n = len(y)
    one = np.ones((n, 1))
    W = np.ones(n) if w is None else w
    sw = np.sqrt(W)

    def fitrss(names):
        X = np.hstack([one] + [blocks[k] for k in names])
        b, *_ = np.linalg.lstsq(X * sw[:, None], y * sw, rcond=None)
        e = y - X @ b
        return float(np.sum(W * e ** 2)), X.shape[1], e

    names = list(blocks)
    full, pf, e = fitrss(names)
    dfe = n - pf
    out = {}
    for k in names:
        red, pr, _ = fitrss([x for x in names if x != k])
        df = pf - pr
        F = ((red - full) / df) / (full / dfe)
        out[k] = dict(df=df, dfe=dfe, F=F, p=stats.f.sf(F, df, dfe), eta2p=(red - full) / (red - full + full))
    return out, e


def robust_tests(y, blocks, n_perm=10000, seed=20261201):
    """HC3 heteroscedasticity-consistent Wald F and Freedman-Lane permutation p for each effect block."""
    n = len(y)
    one = np.ones((n, 1))
    names = list(blocks)
    X = np.hstack([one] + [blocks[k] for k in names])
    cols, start = {}, 1
    for k in names:
        cols[k] = list(range(start, start + blocks[k].shape[1]))
        start += blocks[k].shape[1]
    XtXi = np.linalg.pinv(X.T @ X)
    b = XtXi @ X.T @ y
    e = y - X @ b
    h = np.einsum("ij,jk,ik->i", X, XtXi, X)
    V = XtXi @ (X.T * (e / (1 - h)) ** 2) @ X @ XtXi
    rng = np.random.default_rng(seed)
    out = {}
    for k in names:
        idx = cols[k]
        bk = b[idx]
        W = float(bk @ np.linalg.pinv(V[np.ix_(idx, idx)]) @ bk) / len(idx)
        p_hc3 = float(stats.f.sf(W, len(idx), n - X.shape[1]))
        # Freedman-Lane: permute residuals of the reduced model
        Xr = np.hstack([one] + [blocks[j] for j in names if j != k])
        br = np.linalg.lstsq(Xr, y, rcond=None)[0]
        fit_r, res_r = Xr @ br, y - Xr @ br

        def fstat(yy):
            bf = np.linalg.lstsq(X, yy, rcond=None)[0]
            rf = yy - X @ bf
            rr = yy - Xr @ np.linalg.lstsq(Xr, yy, rcond=None)[0]
            return ((rr @ rr - rf @ rf) / len(idx)) / ((rf @ rf) / (n - X.shape[1]))
        F0 = fstat(y)
        cnt = sum(fstat(fit_r + rng.permutation(res_r)) >= F0 for _ in range(n_perm))
        out[k] = dict(F_hc3=W, p_hc3=p_hc3, p_perm=(cnt + 1) / (n_perm + 1))
    return out


def main():
    doe = load()
    rows_out = []
    for var, lg in (("fn", True), ("zeta", False)):
        rows = [r for r in doe if np.isfinite(f(r[var]))]
        y = np.array([np.log(f(r[var])) if lg else f(r[var]) for r in rows])
        name = "log(fn)" if lg else "zeta"
        base, e = anova(y, design(rows))
        sw = stats.shapiro(e)
        groups = [np.array([y[i] for i, r in enumerate(rows) if r["postura"] == p and r["nivel"] == l])
                  for p, l in itertools.product(POS, NIV)]
        lev = stats.levene(*groups, center="median")
        # order covariate (centred within session)
        order = np.array([r["order"] for r in rows], float)
        for s in ("S2", "S3"):
            m = np.array([r["sesion"] == s for r in rows])
            order[m] = order[m] - np.nanmean(order[m])
        ordm, _ = anova(y, design(rows, order[:, None]))
        # weighted least squares, weights = 1 / cell variance of y
        cellvar = {}
        for p, l in itertools.product(POS, NIV):
            v = np.array([y[i] for i, r in enumerate(rows) if r["postura"] == p and r["nivel"] == l])
            cellvar[(p, l)] = np.var(v, ddof=1)
        w = np.array([1.0 / cellvar[(r["postura"], r["nivel"])] for r in rows])
        wls, _ = anova(y, design(rows), w)
        # rank-transform ANOVA
        rk, _ = anova(stats.rankdata(y), design(rows))
        rob = robust_tests(y, design(rows))

        rows_out.append(dict(response=name, check="Shapiro-Wilk residuals", stat=sw.statistic, p=sw.pvalue, note=f"n={len(y)}"))
        rows_out.append(dict(response=name, check="Brown-Forsythe across 12 cells", stat=lev.statistic, p=lev.pvalue, note=""))
        o = ordm["order"]
        rows_out.append(dict(response=name, check="order within session (covariate)", stat=o["F"], p=o["p"],
                             note=f"F({o['df']},{o['dfe']}), eta2p={o['eta2p']:.3f}"))
        for k in ("posture", "level", "posture x level"):
            rows_out.append(dict(response=name, check=f"OLS {k}", stat=base[k]["F"], p=base[k]["p"], note=f"eta2p={base[k]['eta2p']:.3f}"))
            rows_out.append(dict(response=name, check=f"order-adjusted {k}", stat=ordm[k]["F"], p=ordm[k]["p"], note=f"eta2p={ordm[k]['eta2p']:.3f}"))
            rows_out.append(dict(response=name, check=f"WLS {k}", stat=wls[k]["F"], p=wls[k]["p"], note=f"eta2p={wls[k]['eta2p']:.3f}"))
            rows_out.append(dict(response=name, check=f"rank ANOVA {k}", stat=rk[k]["F"], p=rk[k]["p"], note=f"eta2p={rk[k]['eta2p']:.3f}"))
            rows_out.append(dict(response=name, check=f"HC3 Wald {k}", stat=rob[k]["F_hc3"], p=rob[k]["p_hc3"], note=""))
            rows_out.append(dict(response=name, check=f"Freedman-Lane permutation {k}", stat=float("nan"), p=rob[k]["p_perm"], note="10000 permutations"))
    with open(OUT / "estadistica_robusta.csv", "w", newline="", encoding="utf-8") as fh:
        wr = csv.DictWriter(fh, list(rows_out[0].keys()))
        wr.writeheader()
        wr.writerows(rows_out)
    for r in rows_out:
        print("%-8s %-36s stat=%8.3f  p=%.3g  %s" % (r["response"], r["check"], r["stat"], r["p"], r["note"]))


if __name__ == "__main__":
    main()
