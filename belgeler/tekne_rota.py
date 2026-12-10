#!/usr/bin/env python3
"""README görseli: tekne ikizinin farklı akıntı hızlarında izlediği rota (belgeler/tekne_rota.png).

  python3 belgeler/tekne_rota.py
"""
import sys
from pathlib import Path

KOK = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(KOK))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

import tekne.deney as D  # noqa: E402
from tekne.deney import ayarla, kos  # noqa: E402

izler = {}


class KayitliSim(D.TekneSim):
    """Teknenin gerçek konumunu her adımda kaydeden alt sınıf (yalnız görsel için)."""

    def adim(self, *a, **k):
        r = super().adim(*a, **k)
        izler.setdefault(id(self), []).append((float(self.eta[1]), float(self.eta[0])))   # (doğu, kuzey)
        return r


D.TekneSim = KayitliSim
fig, ax = plt.subplots(figsize=(6.4, 4.6), dpi=110)
for hiz, renk in ((0.0, "#2a6fdb"), (0.1, "#e0a020"), (0.25, "#d9534f")):
    izler.clear()
    r = kos(ayarla("env.current_speed", hiz), seed=0)
    iz = max(izler.values(), key=len)
    ax.plot(*zip(*iz), color=renk, lw=2,
            label=f"akıntı {hiz:g} m/s: bitiş hatası {r['bitis_hatasi_m']:.2f} m, {r['sure_s']:.0f} s")
p = ayarla("env.current_speed", 0.0)
wp = [(w[1], w[0]) for w in p.mission.waypoints]
ax.plot(*zip(*wp), "k--", lw=1, alpha=0.6)
ax.plot(*zip(*wp), "ks", ms=7, label="hedef noktalar")
ax.plot(0, 0, "ko", mfc="white", ms=7, label="başlangıç")
ax.set_xlabel("doğu [m]")
ax.set_ylabel("kuzey [m]")
ax.set_aspect("equal", adjustable="datalim")
ax.grid(alpha=0.3)
ax.legend(fontsize=8, loc="best")
ax.set_title("Tekne ikizi: akıntı arttıkça rota kayıyor")
fig.tight_layout()
yol = KOK / "belgeler" / "tekne_rota.png"
fig.savefig(yol)
print("->", yol)
