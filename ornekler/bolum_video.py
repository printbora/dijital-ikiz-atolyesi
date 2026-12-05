#!/usr/bin/env python3
"""Hazır denetleyiciyle bir bölüm koş ve videosunu (GIF) kaydet: kamera görüyor -> kol alıyor -> kutuya bırakıyor.

  python3 ornekler/bolum_video.py                     # -> cikti/bolum.gif + olay listesi
  python3 ornekler/bolum_video.py --sure 40 --tohum 3 --kamera d435i_color
"""
import argparse
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import kosu  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--sure", type=float, default=45.0)
ap.add_argument("--tohum", type=int, default=0)
ap.add_argument("--kamera", default="yakin", help="yakin, overview (genel) ya da d435i_color (robotun kamerası)")
ap.add_argument("--fps", type=float, default=5.0)
a = ap.parse_args()

kareler, son = [], [-1.0]


def kare(tw):
    if tw.t - son[0] >= 1.0 / a.fps:
        son[0] = tw.t
        kareler.append(tw.camera(depth=False, camera=a.kamera)[0][::2, ::2] if a.kamera != "yakin" else tw.camera(depth=False, camera=a.kamera)[0])


r = kosu.bolum(seed=a.tohum, sure=a.sure, kare_cb=kare)
for t, tur, parca, bilgi in r["olaylar"]:
    print(f"{t:6.2f} s  {tur:12s} küp #{parca} {bilgi}")
print(f"teslim {r['teslim']} / {r['kup']}  ({r['sure']} s)")
import imageio.v2 as iio  # noqa: E402
yol = kosu.KOK / "cikti" / "bolum.gif"
yol.parent.mkdir(exist_ok=True)
iio.mimsave(yol, kareler, duration=1000 / (2 * a.fps), loop=0)   # 2x hızlı
print("video:", yol, len(kareler), "kare")
