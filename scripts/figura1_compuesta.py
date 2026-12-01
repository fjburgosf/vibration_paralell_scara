"""Figura 1 del artículo: (a) fotografía del robot completo de 3 GDL, (b) esquema del mecanismo X-Y.
Usa docs/fotos/robot_3gdl_frente.jpg y figures/fig1_mecanismo.png (generada por fig1.py).
Salida: figures/fig1_robot_y_mecanismo.png (600 dpi).  Uso: python scripts/figura1_compuesta.py
"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from PIL import Image  # noqa: E402

RAIZ = Path(__file__).resolve().parents[1]
foto = Image.open(RAIZ / "docs" / "fotos" / "robot_3gdl_frente.jpg")
esq = Image.open(RAIZ / "figures" / "fig1_mecanismo.png")
ra, rb = foto.width / foto.height, esq.width / esq.height
fig = plt.figure(figsize=(7.16, 7.16 / (ra + rb) + 0.25))
gs = fig.add_gridspec(1, 2, width_ratios=[ra, rb], wspace=0.04)
for k, (img, et) in enumerate(((foto, "(a)"), (esq, "(b)"))):
    ax = fig.add_subplot(gs[0, k])
    ax.imshow(img)
    ax.axis("off")
    ax.set_title(et, loc="left", fontsize=9, fontweight="bold")
fig.savefig(RAIZ / "figures" / "fig1_robot_y_mecanismo.png", dpi=600, bbox_inches="tight", pad_inches=0.02)
