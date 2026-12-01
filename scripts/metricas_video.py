"""Second simulated review, comment 4: what the video position error measures.

Same reconstruction and alignment as the repository's tray_video.py (spatial registration of the video to the
commanded contour by rotation, translation and mirror). The error is then computed two ways:
  - centred: mean x-y offset of each run removed before the RMSE (the value reported so far);
  - registered, not centred: no mean removal after the registration.
An absolute positioning error cannot be obtained, since the registration itself uses the commanded contour.
Output: results/review2_video_metrics.csv
Usage : python scripts/24_video_metrics.py
"""
import csv
import json
import os
import sys
import tempfile
import warnings
from pathlib import Path

import numpy as np

warnings.filterwarnings("ignore")
REPO = Path(__file__).resolve().parents[1]  # carpeta paper1-tecnologicas
ROOT = REPO
sys.path.insert(0, str(REPO / "scripts"))
sys.path.insert(0, str(REPO / "scripts" / "lib"))
os.environ["FF_FIJO"] = "0.5"
import modelo5b as m  # noqa: E402
import video_real as vr  # noqa: E402
from video_lib import sincronizar  # noqa: E402
from identificacion import cargar, const_inercia, train  # noqa: E402
from indice import indice  # noqa: E402

res = json.load(open(REPO / "results" / "identificacion_ff0.5.json", encoding="utf-8"))
p, pc = res["params"], res["params_const"]
tau_rig = json.load(open(REPO / "results" / "perfiles.json", encoding="utf-8"))["rigido_tau"]
Mc, _ = m.masa(*vr.ik(0.075, 0.200))
EXCL = {"2026-11-23_16-15-55"}
out = []
for r in [r for r in indice() if r["tipo"] == "trayectoria"]:
    s = sincronizar(r["carpeta"], r["sesion"])
    if s is None:
        continue
    vp, lag, rs = s
    v = np.genfromtxt(vp, delimiter=",", names=True)
    c = cargar(r)
    k = (v["t_s"] >= lag + c["t"][0] - 1.0) & (v["t_s"] <= lag + c["t"][-1] + 1.0)
    tmp = tempfile.NamedTemporaryFile(suffix=".csv", delete=False).name
    with open(vp) as f:
        hdr = f.readline().strip()
    np.savetxt(tmp, np.array([list(x) for x in v[k]]), delimiter=",", fmt="%.4f", header=hdr, comments="")
    try:
        rec = vr.reconstruir(tmp, r["carpeta"], verbose=False)
    except Exception:
        continue
    finally:
        os.unlink(tmp)
    tv, Pv = rec["t"], rec["P"]

    def efector(q):
        return np.array([m.fk(a, b)[2] for a, b in q]) * 1000
    qm, _, _ = m.simular(c, p)
    qk, _, _ = m.simular(const_inercia(c, Mc), pc)
    td = c["t"] - tau_rig
    Pr = efector(np.column_stack([np.interp(td, c["t"], c["q1c"]), np.interp(td, c["t"], c["q2c"])]))
    w = (tv >= c["t"][0] + 0.3) & (tv <= c["t"][-1])

    def err(Pp, centre):
        Pi = np.column_stack([np.interp(tv[w], c["t"], Pp[:, i]) for i in range(2)])
        E = Pv[w] - Pi
        off = np.hypot(*E.mean(0))
        if centre:
            E = E - E.mean(0)
        return float(np.sqrt(np.mean(np.sum(E ** 2, 1)))), float(off)
    row = dict(run=r["nombre"][:19], tray=r["nivel"], set="train" if r in train else "test",
               valid=r["nombre"][:19] not in EXCL)
    for name, Pp in (("Mq", efector(qm)), ("const", efector(qk)), ("rigid", Pr)):
        row[f"{name}_centred"], row[f"{name}_offset"] = err(Pp, True)
        row[f"{name}_registered"], _ = err(Pp, False)
    out.append(row)
    print(row["run"], row["tray"], row["set"], "Mq %.2f/%.2f const %.2f/%.2f" % (row["Mq_centred"], row["Mq_registered"], row["const_centred"], row["const_registered"]), flush=True)
with open(REPO / "results" / "metricas_video.csv", "w", newline="", encoding="utf-8") as f:
    wr = csv.DictWriter(f, list(out[0].keys()))
    wr.writeheader()
    wr.writerows(out)
T = [r for r in out if r["set"] == "test" and r["valid"]]
from scipy import stats  # noqa: E402
for metric in ("centred", "registered"):
    a, b = np.array([r[f"Mq_{metric}"] for r in T]), np.array([r[f"const_{metric}"] for r in T])
    d = b - a
    h = stats.t.ppf(0.975, len(d) - 1) * d.std(ddof=1) / np.sqrt(len(d))
    print("%-10s n=%d  M(q) %.2f  const %.2f  rigid %.2f  diff %.2f (CI %.2f-%.2f) better %d  Wilcoxon p=%.4f" % (
        metric, len(T), a.mean(), b.mean(), np.mean([r[f"rigid_{metric}"] for r in T]), d.mean(), d.mean() - h, d.mean() + h,
        (d > 0).sum(), stats.wilcoxon(a, b).pvalue))
print("mean offset removed by centring (M(q)): %.2f mm" % np.mean([r["Mq_offset"] for r in T]))
