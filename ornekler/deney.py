#!/usr/bin/env python3
"""Deney ortamı: ikizde TEK bir şeyi değiştir, aynı görevi birkaç tohumla (seed) koş, sonucu tabloya dök.

  python3 ornekler/deney.py --ayar conveyor.tilt_deg --degerler 0 2 4 6
  python3 ornekler/deney.py --ayar kalibrasyon.kamera_x_mm --degerler 0 3 6 10 --tohum 3
  python3 ornekler/deney.py --hazir                  # deneyler.yaml'daki tüm hazır deneyleri koş -> deneyler/

--ayar biçimleri:
  grup.alan                TwinParams alanı (dobot_twin/params.py), ör. arm.cmd_latency, camera.depth_noise_at_1m,
                           parts.mass, conveyor.tilt_deg, timestep
  sahne.kup_surtunme       küp VE bant yüzeyinin sürtünme katsayısı (scene.py'de küp 1.0, bant 0.9)
  kalibrasyon.kamera_x_mm  gerçek kamera, denetleyicinin bildiği yerden x yönünde bu kadar kayık (el-göz hatası);
                           kamera_y_mm, kamera_z_mm, kamera_yaw_deg de var
  denetleyici.AD           cell/controller_baseline.py içindeki sabit, ör. denetleyici.BELT_SPEED
"""
from __future__ import annotations

import argparse
import importlib
import json
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import kosu  # noqa: E402

KOK = kosu.KOK
OLAYLAR = ("delivered", "wrong_bin", "dropped", "fell_off_belt", "crushed", "knocked", "no_seal", "alarm")
TR = {"delivered": "teslim", "wrong_bin": "yanlış kutu", "dropped": "düşürülen", "fell_off_belt": "banttan düşen",
      "crushed": "ezilen", "knocked": "çarpılan", "no_seal": "vakum tutmadı", "alarm": "kol alarmı"}


def _uygula(ayar: str, deger: float):
    """(params değiştirici, ikiz değiştirici, denetleyici modülü) döndürür."""
    from dobot_twin.params import TwinParams
    p = TwinParams.fablab()
    ikiz_ayar = None
    den = importlib.reload(importlib.import_module("cell.controller_baseline"))   # önceki işin değişikliği kalmasın
    kat, _, alan = ayar.partition(".")
    if hasattr(p, kat):                          # TwinParams alanı: arm.cmd_latency, conveyor.tilt_deg, timestep ...
        hedef = p
        yol = ayar.split(".")
        for a in yol[:-1]:
            hedef = getattr(hedef, a)
        eski = getattr(hedef, yol[-1])
        setattr(hedef, yol[-1], type(eski)(deger) if isinstance(eski, (int, float)) else deger)
    elif ayar == "sahne.kup_surtunme":
        def ikiz_ayar(tw):
            # MuJoCo iki geomun sürtünmesinden BÜYÜK olanı kullanır: yalnız küpü değiştirmek bant (0,9) varken etkisizdir
            for g in [*tw._part_geom, tw.m.geom("belt").id]:
                tw.m.geom_friction[g][0] = deger
    elif kat == "kalibrasyon":
        from cell.api import perturb_camera
        d = dict(kamera_x_mm=0, kamera_y_mm=0, kamera_z_mm=0, kamera_yaw_deg=0)
        d[alan] = deger

        def ikiz_ayar(tw):
            perturb_camera(tw, d["kamera_x_mm"] / 1000, d["kamera_y_mm"] / 1000, d["kamera_z_mm"] / 1000,
                           0.0, 0.0, d["kamera_yaw_deg"])
    elif kat == "denetleyici":
        setattr(den, alan, type(getattr(den, alan))(deger))
    else:
        raise SystemExit(f"bilinmeyen ayar: {ayar}")
    return p, ikiz_ayar, den


def _tek(args):
    ayar, deger, tohum, sure, kup = args
    p, ikiz_ayar, den = _uygula(ayar, deger)
    t0 = time.time()
    try:
        r = kosu.bolum(p, seed=tohum, sure=sure, kup=kup, denetleyici=den, ikiz_ayar=ikiz_ayar)
        r["hata"] = ""
    except Exception as e:                      # ör. çok büyük zaman adımında fizik patlar: bu da bir sonuçtur
        r = {"say": {}, "teslim": 0, "kup": kup, "sure": 0.0, "ilk_teslim_s": None, "alarm": "", "olaylar": [],
             "hata": f"{type(e).__name__}: {e}"[:120]}
    r["duvar_s"] = time.time() - t0
    r.update(ayar=ayar, deger=deger, tohum=tohum)
    return r


def deney(ayar, degerler, tohumlar=(0, 1, 2), sure=60.0, kup=6, is_say=None):
    isler = [(ayar, d, t, sure, kup) for d in degerler for t in tohumlar]
    with ProcessPoolExecutor(is_say) as ex:
        sonuc = list(ex.map(_tek, isler))
    satirlar = []
    for d in degerler:
        rs = [r for r in sonuc if r["deger"] == d]
        n = len(rs)
        top = {k: sum(r["say"].get(k, 0) for r in rs) for k in OLAYLAR}
        top["alarm"] += sum(1 for r in rs if r["alarm"])
        ilk = [r["ilk_teslim_s"] for r in rs if r["ilk_teslim_s"] is not None]
        satirlar.append({"deger": d, "teslim_orani": top["delivered"] / (kup * n), **{TR[k]: top[k] for k in OLAYLAR},
                         "ilk_teslim_s": round(sum(ilk) / len(ilk), 1) if ilk else None,
                         "gercek_zaman_kati": round(sum(r["sure"] for r in rs) / max(1e-9, sum(r["duvar_s"] for r in rs)), 1),
                         "hata": "; ".join(sorted({r["hata"] for r in rs if r["hata"]}))})
    return satirlar, sonuc


def tablo_md(ayar, satirlar, kup, n_tohum):
    basl = ["değer", "teslim %", "ezilen", "vakum tutmadı (deneme)", "banttan düşen", "düşürülen", "yanlış kutu", "çarpılan",
            "kol alarmı", "ilk teslim [s]", "sim hızı (×gerçek)"]
    out = [f"`{ayar}` — her değer {n_tohum} tohum × {kup} küp\n", "| " + " | ".join(basl) + " |",
           "|" + "---|" * len(basl)]
    for s in satirlar:
        h = f" ⚠ {s['hata']}" if s["hata"] else ""
        out.append(f"| {s['deger']} | {100 * s['teslim_orani']:.0f} | {s['ezilen']} | {s['vakum tutmadı']} | "
                   f"{s['banttan düşen']} | {s['düşürülen']} | {s['yanlış kutu']} | {s['çarpılan']} | {s['kol alarmı']} | "
                   f"{s['ilk_teslim_s'] if s['ilk_teslim_s'] is not None else '—'} | {s['gercek_zaman_kati']}{h} |")
    return "\n".join(out)


def grafik(ayar, satirlar, yol):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    x = [s["deger"] for s in satirlar]
    fig, ax = plt.subplots(figsize=(5.5, 3.2), dpi=110)
    ax.plot(x, [100 * s["teslim_orani"] for s in satirlar], "o-", color="#2a6fdb", lw=2, label="teslim %")
    kayip = [s["ezilen"] + s["banttan düşen"] + s["düşürülen"] + s["yanlış kutu"] + s["çarpılan"] for s in satirlar]
    ax2 = ax.twinx()
    ax2.bar(x, kayip, width=(max(x) - min(x) or 1) / (3 * len(x)), color="#d9534f", alpha=0.35, label="kayıp küp")
    ax.set_ylim(0, 105)
    ax.set_xlabel(ayar)
    ax.set_ylabel("teslim %", color="#2a6fdb")
    ax2.set_ylabel("kayıp küp (toplam)", color="#d9534f")
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(yol)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ayar")
    ap.add_argument("--degerler", nargs="+", type=float)
    ap.add_argument("--tohum", type=int, default=5, help="kaç farklı rastgele senaryo (seed)")
    ap.add_argument("--sure", type=float, default=80.0, help="bölüm süresi [s, simülasyon zamanı]")
    ap.add_argument("--kup", type=int, default=6)
    ap.add_argument("--is", dest="paralel", type=int, default=8, help="paralel süreç sayısı")
    ap.add_argument("--hazir", action="store_true", help="deneyler/hazir.json'daki tüm deneyleri koş")
    ap.add_argument("--yeniden", action="store_true", help="--hazir: sonucu olan deneyleri de tekrar koş")
    ap.add_argument("--cikti", default=str(KOK / "deneyler"))
    a = ap.parse_args()
    cikti = Path(a.cikti)
    cikti.mkdir(parents=True, exist_ok=True)
    if a.hazir:
        liste = json.loads((KOK / "deneyler" / "hazir.json").read_text())
    elif a.ayar and a.degerler:
        liste = [{"ayar": a.ayar, "degerler": a.degerler}]
    else:
        ap.error("--ayar ve --degerler ya da --hazir ver")
    for d in liste:
        if a.hazir and not a.yeniden and (cikti / f"{d['ayar'].replace('.', '_')}.json").exists():
            print(f"{d['ayar']}: sonuç var, atlandı (--yeniden ile tekrar koş)")
            continue
        t0 = time.time()
        satirlar, ham = deney(d["ayar"], d["degerler"], range(a.tohum), a.sure, a.kup, a.paralel)
        ad = d["ayar"].replace(".", "_")
        md = tablo_md(d["ayar"], satirlar, a.kup, a.tohum)
        if d.get("ne"):
            md = f"**{d['ne']}**\n\n" + md
        (cikti / f"{ad}.md").write_text(md + "\n")
        (cikti / f"{ad}.json").write_text(json.dumps({"ayar": d["ayar"], "satirlar": satirlar,
                                                      "ham": [{k: v for k, v in r.items() if k != "olaylar"} for r in ham]},
                                                     ensure_ascii=False, indent=1, default=str))
        grafik(d["ayar"], satirlar, cikti / f"{ad}.png")
        print(md)
        print(f"({time.time() - t0:.0f} s) -> {cikti / ad}.{{md,json,png}}\n", flush=True)


if __name__ == "__main__":
    main()
