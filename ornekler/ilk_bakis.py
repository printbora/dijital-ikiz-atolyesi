#!/usr/bin/env python3
"""İlk bakış: ikizi kur, banda 3 küp koy, birkaç saniye çalıştır; genel görünümü, kamera rengini ve derinliğini kaydet.

  python3 ornekler/ilk_bakis.py            # -> cikti/ilk_bakis_{genel,kamera,derinlik}.png
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import kosu  # noqa: E402  (yol ve MUJOCO_GL ayarı)
from dobot_twin.params import TwinParams  # noqa: E402
from dobot_twin.sim import DobotTwin  # noqa: E402

cikti = kosu.KOK / "cikti"
cikti.mkdir(exist_ok=True)
tw = DobotTwin(TwinParams.fablab())
tw.reset(seed=0)
for i, renk in enumerate(("red", "green", "yellow")):
    tw.spawn(renk, lateral=0.01 * (i - 1), yaw=0.4 * i, along=-0.25 + 0.08 * i)
tw.conveyor(0.06)                           # bant 6 cm/s
tw.step(2.0)                                # 2 s simülasyon
genel, _ = tw.camera(depth=False, camera="overview")
rgb, derinlik_mm = tw.camera(depth=True)    # D435 gibi: renk + hizalı derinlik (mm, 0 = veri yok)

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
plt.imsave(cikti / "ilk_bakis_genel.png", genel)
plt.imsave(cikti / "ilk_bakis_kamera.png", rgb)
d = derinlik_mm.astype(float)
d[d == 0] = np.nan                          # veri yok = beyaz
plt.imsave(cikti / "ilk_bakis_derinlik.png", np.nan_to_num(d, nan=np.nanmax(d)), cmap="viridis")
print("küpler (gerçek konum, yalnız değerlendirme için):")
for s in tw.part_states():
    print(f"  #{s['id']} {s['color']:7s} x={s['pos'][0]:+.3f} y={s['pos'][1]:+.3f} z={s['pos'][2]:.3f} m")
print(f"derinlikte verisiz piksel oranı: {(derinlik_mm == 0).mean():.1%} (D435 gölgeleri, kenar delikleri)")
print("kaydedildi:", *sorted(p.name for p in cikti.glob("ilk_bakis_*.png")))
tw.close()
