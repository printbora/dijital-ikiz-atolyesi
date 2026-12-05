#!/usr/bin/env python3
"""Canlı ikizin algılamasını DONANIMSIZ dene: gerçek D435 karesini (renk + derinlik) oku, küpleri bul, çiz.

  python3 canli/kayittan_dene.py                          # canli/ornek_kare_gercek.npz -> cikti/canli_algi.png
  python3 canli/kayittan_dene.py kendi_karem.npz

Kare 21.11.2026'da gerçek hücrede alındı (9 küp; bantta 8). Algılama hepsini bulamıyor: bu bilerek bırakılmış bir
alıştırma (görüş alanı sınırı S_GORUS, renk eşikleri, bitişik küplerin bölünmesi). Kesikli bant bölgesi görüntüde
gerçek banttan biraz sağa kayık: kalibrasyon 06.11'de yapıldı, kare 21.11'de alındı - kamera/bant arada oynamış.
Gerçek dünyada kalibrasyon ESKİR; ikiz bunu ancak siz ölçüp güncellerseniz bilir.
"""
import json
import sys
from pathlib import Path

import numpy as np

BURASI = Path(__file__).resolve().parent
sys.path.insert(0, str(BURASI))
import ikiz_rviz as I  # noqa: E402  (ROS kurulu değilse de içe aktarılır)

kare = np.load(sys.argv[1] if len(sys.argv) > 1 else BURASI / "ornek_kare_gercek.npz")
rgb, dep, K = kare["rgb"], kare["depth_mm"], kare["K"]
T = np.array(json.loads((BURASI / "T_0611_temas2.json").read_text())["T_base_cam"])   # kamera -> kol tabanı
kupler, _ = I.kupleri_bul(rgb, dep, K, T)
for k in kupler:
    print(f"{k['renk']:8s} x={k['x']:7.1f} y={k['y']:7.1f} z={k['z']:6.1f} mm  açı={np.degrees(k['aci']):5.1f}°")

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
Ti = np.linalg.inv(T)
fig, ax = plt.subplots(1, 2, figsize=(12, 4.6), dpi=100)
ax[0].imshow(rgb)
for k in kupler:                                   # 3B tahmini görüntüye geri izdüşür: algı doğru mu?
    c = Ti[:3, :3] @ (np.array([k["x"], k["y"], k["z"]]) / 1000) + Ti[:3, 3]
    u, v = (K @ (c / c[2]))[:2]
    ax[0].plot(u, v, "w+", ms=14, mew=2)
    ax[0].text(u + 8, v - 8, k["renk"].translate(str.maketrans("ıış", "iis")), color="w", fontsize=9)
uv = I.bant_poligonu(Ti, K, I.BANT_Z, I.S_BAS, I.S_GORUS, 0)
ax[0].plot(*np.vstack([uv, uv[:1]]).T, "c--", lw=1)
ax[0].set_title("gerçek kamera + algılanan küpler (kesikli: işlenen bant bölgesi)")
d = dep.astype(float)
d[d == 0] = np.nan
ax[1].imshow(d, cmap="viridis")
ax[1].set_title("hizalı derinlik [mm] (beyaz = veri yok)")
for a in ax:
    a.axis("off")
fig.tight_layout(rect=(0, 0, 1, 0.95))
yol = BURASI.parent / "cikti" / "canli_algi.png"
yol.parent.mkdir(exist_ok=True)
fig.savefig(yol)
print("->", yol)
