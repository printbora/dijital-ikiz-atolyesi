#!/usr/bin/env python3
"""Bir STL'yi simülasyona hazırlamadan önce incele: birim tahmini, boyutlar, kapalılık, hacim, kütle merkezi, atalet;
sonunda yapıştırmaya hazır bir MuJoCo (MJCF) gövde parçası yazar. Yalnız numpy gerekir.

  python3 araclar/stl_incele.py parca.stl                      # birimi tahmin eder
  python3 araclar/stl_incele.py parca.stl --birim mm --kutle 0.35   # tartılmış kütle [kg] ile atalet
  python3 araclar/stl_incele.py parca.stl --birim mm --yogunluk 1240 --doluluk 0.3   # PLA, %30 doluluk (kaba)

Notlar
  * STL'de birim, kütle, malzeme, renk, eklem YOKTUR: yalnız üçgenler. Birim CAD'den dışa aktarırken seçilir
    (çoğunlukla mm). Bu araç kutu boyutuna bakıp TAHMİN eder; doğrusunu öğrenciye sor.
  * Hacim ve atalet ancak mesh KAPALI (su geçirmez) ise anlamlıdır. Açık mesh uyarısı görürsen tartılmış kütleyi
    kullan ve ataleti kutu yaklaşımıyla al (--kutle verildiğinde araç ikisini de yazar).
  * 3B baskı parçası içi dolu değildir: --doluluk ile kabaca düzelt, en iyisi tart.
"""
from __future__ import annotations

import argparse
import struct
from pathlib import Path

import numpy as np


def stl_oku(yol: Path) -> np.ndarray:
    """-> (N, 3, 3) üçgen köşeleri. İkili ve ASCII STL."""
    veri = yol.read_bytes()
    if len(veri) >= 84:
        n = struct.unpack("<I", veri[80:84])[0]
        if 84 + 50 * n == len(veri):                                  # ikili STL
            dt = np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")])
            return np.frombuffer(veri, dt, count=n, offset=84)["v"].astype(np.float64)
    metin = veri.decode("ascii", errors="ignore").split()
    v = [[float(metin[i + 1]), float(metin[i + 2]), float(metin[i + 3])] for i in range(len(metin)) if metin[i] == "vertex"]
    if not v or len(v) % 3:
        raise SystemExit(f"{yol}: STL okunamadı")
    return np.asarray(v, np.float64).reshape(-1, 3, 3)


def kapali_mi(tri: np.ndarray, tol: float):
    """Her kenar tam iki üçgende ve zıt yönde mi? -> (kapalı, açık kenar sayısı, tutarsız kenar sayısı)"""
    k = np.round(tri.reshape(-1, 3) / tol).astype(np.int64)
    _, idx = np.unique(k, axis=0, return_inverse=True)
    f = idx.reshape(-1, 3)
    kenar = np.concatenate([f[:, [0, 1]], f[:, [1, 2]], f[:, [2, 0]]])
    sirasiz = np.sort(kenar, axis=1)
    _, ters, say = np.unique(sirasiz, axis=0, return_inverse=True, return_counts=True)
    acik = int((say == 1).sum())
    fazla = int((say > 2).sum())
    yon = np.where(kenar[:, 0] < kenar[:, 1], 1, -1)                 # aynı kenar iki üçgende zıt yönlü olmalı
    toplam = np.zeros(len(say), np.int64)
    np.add.at(toplam, ters, yon)
    tutarsiz = int(((say == 2) & (toplam != 0)).sum())
    return acik == 0 and fazla == 0 and tutarsiz == 0, acik + fazla, tutarsiz


def kutle_ozellikleri(tri: np.ndarray):
    """Kapalı mesh, yoğunluk 1: hacim, kütle merkezi, kütle merkezine göre atalet tensörü (işaretli dörtyüzlüler)."""
    a, b, c = tri[:, 0], tri[:, 1], tri[:, 2]
    det = np.einsum("ij,ij->i", a, np.cross(b, c))                   # 6 x işaretli dörtyüzlü hacmi
    V = det.sum() / 6.0
    com = (det[:, None] * (a + b + c)).sum(0) / (24.0 * V)
    C0 = np.array([[2, 1, 1], [1, 2, 1], [1, 1, 2]]) / 120.0         # birim dörtyüzlünün ikinci momentleri
    A = np.stack([a, b, c], axis=2)                                   # sütunlar = köşeler
    C = np.einsum("n,nij,jk,nlk->il", det, A, C0, A)                  # orijine göre kovaryans
    C = C - V * np.outer(com, com)                                    # kütle merkezine taşı
    I = np.trace(C) * np.eye(3) - C
    return V, com, I


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("stl")
    ap.add_argument("--birim", choices=("mm", "cm", "m", "inch"), help="STL'nin birimi (vermezsen tahmin edilir)")
    ap.add_argument("--kutle", type=float, help="tartılmış kütle [kg] (en güvenilir)")
    ap.add_argument("--yogunluk", type=float, default=1240.0, help="malzeme yoğunluğu [kg/m^3] (PLA ~1240, ABS ~1050, Al 2700)")
    ap.add_argument("--doluluk", type=float, default=1.0, help="3B baskı etkin doluluk oranı (0-1), kaba düzeltme")
    ap.add_argument("--ad", default=None, help="MJCF'deki gövde adı")
    a = ap.parse_args()
    yol = Path(a.stl)
    tri = stl_oku(yol)
    ham_kutu = tri.reshape(-1, 3).max(0) - tri.reshape(-1, 3).min(0)
    olcek = {"mm": 1e-3, "cm": 1e-2, "m": 1.0, "inch": 0.0254}
    if a.birim is None:
        en_buyuk = ham_kutu.max()
        tahmin = "mm" if en_buyuk > 5 else "m"                         # 5'ten büyük: büyük olasılıkla mm
        print(f"! birim verilmedi: en büyük boyut {en_buyuk:.3g} -> '{tahmin}' TAHMİN EDİLDİ. Doğrusunu sor (--birim).")
        a.birim = tahmin
    s = olcek[a.birim]
    tri_m = tri * s
    lo, hi = tri_m.reshape(-1, 3).min(0), tri_m.reshape(-1, 3).max(0)
    kutu = hi - lo
    print(f"dosya          {yol.name}   {len(tri)} üçgen")
    print(f"birim          {a.birim} -> metre ölçeği {s:g}")
    print(f"boyut [mm]     x {kutu[0] * 1000:.1f}  y {kutu[1] * 1000:.1f}  z {kutu[2] * 1000:.1f}")
    print(f"kutu [mm]      min {np.round(lo * 1000, 1).tolist()}  max {np.round(hi * 1000, 1).tolist()}")
    if np.linalg.norm((lo + hi) / 2) > 2 * kutu.max():
        print("! orijin parçadan çok uzakta: CAD'de dışa aktarma orijinini kontrol et (eklem ekseni orijinde olmalı)")
    if len(tri) > 50000:
        print(f"! {len(tri)} üçgen: görsel mesh için 20-50 bine indir (Blender Decimate, MeshLab), çarpışma için zaten basit şekil kullan")

    kapali, acik, tutarsiz = kapali_mi(tri_m, tol=max(kutu.max() * 1e-6, 1e-9))
    V, com, I1 = kutle_ozellikleri(tri_m)
    if V < 0:
        print("! hacim negatif: üçgen normalleri içe dönük. MeshLab/Blender'da 'normalleri çevir'")
        V, I1 = -V, -I1
    print(f"kapalı mı      {'EVET' if kapali else f'HAYIR ({acik} açık/çoklu kenar, {tutarsiz} yönü tutarsız kenar)'}")
    if not kapali:
        print("! açık mesh: hacim/atalet güvenilmez. Onar (MeshLab 'Close Holes', Blender 3D-Print Toolbox) ya da kutle + kutu ataleti kullan")
    print(f"hacim          {V * 1e6:.2f} cm^3")
    m = a.kutle if a.kutle else V * a.yogunluk * a.doluluk
    kaynak = "tartı" if a.kutle else f"hacim x {a.yogunluk:g} kg/m^3 x doluluk {a.doluluk:g} (TAHMİN)"
    I = I1 * (m / V) if V > 0 else np.zeros((3, 3))
    ana, eksen = np.linalg.eigh(I)
    kutu_I = m / 12 * np.array([kutu[1] ** 2 + kutu[2] ** 2, kutu[0] ** 2 + kutu[2] ** 2, kutu[0] ** 2 + kutu[1] ** 2])
    print(f"kütle          {m * 1000:.1f} g   ({kaynak})")
    print(f"kütle merkezi  {np.round(com * 1000, 2).tolist()} mm  (STL orijinine göre)")
    print(f"atalet [kg m^2] (kütle merkezinde, STL eksenlerinde)\n{np.array2string(I, precision=3, suppress_small=False)}")
    print(f"asal ataletler {np.array2string(ana, precision=3)}   karşılaştırma, dolu kutu: {np.array2string(kutu_I, precision=3)}")
    if not kapali:
        I = np.diag(kutu_I)
        com = (lo + hi) / 2
        print("-> açık mesh: aşağıdaki MJCF'de kutu ataleti ve kutu merkezi kullanıldı")

    ad = a.ad or yol.stem
    ixx, iyy, izz, ixy, ixz, iyz = I[0, 0], I[1, 1], I[2, 2], I[0, 1], I[0, 2], I[1, 2]
    print(f"""
<!-- MJCF parçası ({ad}); <asset> içine mesh, <worldbody> içine gövde. Çarpışma için mesh yerine basit şekil önerilir:
     MuJoCo mesh çarpışmasında meshin DIŞBÜKEY ZARFINI kullanır (oyuklar dolar). -->
<asset>
  <mesh name="{ad}" file="{yol.name}" scale="{s:g} {s:g} {s:g}"/>
</asset>
<body name="{ad}" pos="0 0 0">
  <!-- <joint .../> ya da serbest gövde için <freejoint/> -->
  <inertial pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" mass="{m:.5f}" fullinertia="{ixx:.4e} {iyy:.4e} {izz:.4e} {ixy:.4e} {ixz:.4e} {iyz:.4e}"/>
  <geom type="mesh" mesh="{ad}" contype="0" conaffinity="0" group="1"/>   <!-- yalnız görüntü -->
  <geom type="box" pos="{(lo[0] + hi[0]) / 2:.5f} {(lo[1] + hi[1]) / 2:.5f} {(lo[2] + hi[2]) / 2:.5f}" size="{kutu[0] / 2:.5f} {kutu[1] / 2:.5f} {kutu[2] / 2:.5f}" mass="0"/>   <!-- çarpışma: kaba kutu, uygun şekille değiştir -->
</body>""")


if __name__ == "__main__":
    main()
