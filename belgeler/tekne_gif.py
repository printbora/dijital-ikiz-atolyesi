#!/usr/bin/env python3
"""README GIF'i: tekne ikizi akıntısız ve 0,25 m/s akıntıda yan yana (belgeler/tekne.gif).

  python3 belgeler/tekne_gif.py
"""
import math
import sys
from pathlib import Path

KOK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KOK))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Polygon  # noqa: E402
from PIL import Image  # noqa: E402

import tekne.deney as D  # noqa: E402
from tekne.deney import ayarla, kos  # noqa: E402

ADIM_S = 0.5          # GIF karesi başına simülasyon süresi [s]
kayit = {}


class KayitliSim(D.TekneSim):
    """Durumu ADIM_S'de bir kaydeden alt sınıf (yalnız görsel için; fizik değişmez)."""

    def adim(self, *a, **k):
        r = super().adim(*a, **k)
        if round(self.t / self.p.timestep) % round(ADIM_S / self.p.timestep) == 0:
            kayit.setdefault(id(self), []).append(
                (self.t, float(self.eta[0]), float(self.eta[1]), float(self.eta[2]),
                 tuple(float(x) for x in self._itki_komut)))
        return r


D.TekneSim = KayitliSim
kosular = []
for hiz in (0.0, 0.25):
    kayit.clear()
    r = kos(ayarla("env.current_speed", hiz), seed=0)
    kosular.append((hiz, max(kayit.values(), key=len), r))

wp = [(w[1], w[0]) for w in ayarla("env.current_speed", 0).mission.waypoints]   # (doğu, kuzey)
fig, eksenler = plt.subplots(1, 2, figsize=(10, 4.9), dpi=80)
ogeler = []
for ax, (hiz, iz, r) in zip(eksenler, kosular):
    ax.set_xlim(-4, 26)
    ax.set_ylim(-4, 25)
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_xlabel("doğu [m]")
    ax.set_ylabel("kuzey [m]")
    ax.set_title("akıntı yok" if hiz == 0 else f"akıntı {hiz:g} m/s (doğuya)", fontsize=13)
    ax.plot([0, *[p[0] for p in wp]], [0, *[p[1] for p in wp]], "k--", lw=1, alpha=0.5)
    ax.plot(*zip(*wp), "ks", ms=9)
    ax.plot(0, 0, "ko", mfc="white", ms=8)
    if hiz:
        for y in (9, 15):
            ax.annotate("", xy=(23, y), xytext=(18, y), arrowprops=dict(arrowstyle="->", color="#4aa3df", lw=2))
        ax.text(18, 16.2, "akıntı", color="#4aa3df")
    cizgi, = ax.plot([], [], color="#d9534f" if hiz else "#2a6fdb", lw=2)
    govde = Polygon([[0, 0]] * 5, closed=True, fc="#f5a623", ec="k", lw=1.5, zorder=5)
    ax.add_patch(govde)
    yazi = ax.text(25.5, -3.5, "", ha="right", va="bottom", family="monospace", fontsize=9,
                   bbox=dict(fc="white", ec="0.7"), zorder=6)
    ogeler.append((iz, r, cizgi, govde, yazi))
fig.tight_layout()

kareler = []
n = max(len(o[0]) for o in ogeler)
for k in range(n + 8):                                  # sonda 8 kare bekle
    for iz, r, cizgi, govde, yazi in ogeler:
        i = min(k, len(iz) - 1)
        t, kz, dg, psi, itki = iz[i]
        cizgi.set_data([p[2] for p in iz[:i + 1]], [p[1] for p in iz[:i + 1]])
        L, B = 4.9, 2.4                                  # WAM-V boyu / genişliği [m]
        c, s = math.cos(psi), math.sin(psi)              # psi: kuzeyden saat yönünde
        pts = [(L / 2, 0), (L / 4, B / 2), (-L / 2, B / 2), (-L / 2, -B / 2), (L / 4, -B / 2)]
        govde.set_xy([(dg + x * s + y * c, kz + x * c - y * s) for x, y in pts])
        bitti = i == len(iz) - 1
        durum = ("GÖREV TAMAM" if r["tamam"] else "hedefte değil") if bitti else "yolda"
        yazi.set_text(f"t = {t:5.1f} s  {durum}\nsol motor {itki[0]:5.0f} N\nsağ motor {itki[1]:5.0f} N"
                      + (f"\nbitiş hatası {r['bitis_hatasi_m']:.2f} m" if bitti else ""))
    fig.canvas.draw()
    kareler.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))

q = [im.quantize(64, method=Image.FASTOCTREE, dither=0) for im in kareler]
yol = KOK / "belgeler" / "tekne.gif"
q[0].save(yol, save_all=True, append_images=q[1:], duration=[100] * (len(q) - 1) + [2500], loop=0, optimize=True)
print(f"{yol.name}: {len(q)} kare, {yol.stat().st_size // 1024} KB")
