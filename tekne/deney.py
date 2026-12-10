"""Tekne waypoint görevini ve tek parametre taramalarını koşturan deney katmanı."""

import argparse
import copy
from dataclasses import is_dataclass
from pathlib import Path
import math

import numpy as np

from .arayuz import SimTekne
from .denetleyici import Dagitici, PID, ornekle, planla
from .params import TwinParams
from .sim import TekneSim, wrap


def _olculen_durum(olcum) -> tuple[np.ndarray, np.ndarray]:
    eta = np.array((olcum.kuzey, olcum.dogu, olcum.yon), dtype=float)
    c, s = math.cos(olcum.yon), math.sin(olcum.yon)
    nu = np.array(
        (
            c * olcum.v_kuzey + s * olcum.v_dogu,
            -s * olcum.v_kuzey + c * olcum.v_dogu,
            olcum.donus_hizi,
        )
    )
    return eta, nu


def kos(p: TwinParams, seed: int = 0, nominal: TwinParams | None = None) -> dict:
    """Waypoint görevini koştur ve başarı, hata ve olayları döndür.

    ``p`` gerçek teknenin, ``nominal`` ise denetleyicinin bildiği parametrelerdir.
    Denetleyici döngüsü simülasyona yalnız :class:`SimTekne` üzerinden erişir.
    """

    bilinen = nominal if nominal is not None else TwinParams()
    sim = TekneSim(p, seed)
    sim.eta[2] = p.mission.start_heading
    tekne = SimTekne(sim)

    # Başlangıç yönü koşucu tarafından yazıldı; plan ilk taze IMU örneğinden kurulur.
    tekne.bekle()
    ilk_olcum = tekne.olcum()
    ilk_eta, _ = _olculen_durum(ilk_olcum)
    plan_parametreleri = copy.deepcopy(bilinen)
    plan_parametreleri.mission = copy.deepcopy(p.mission)
    noktalar = planla(ilk_eta, plan_parametreleri)
    pid = PID(bilinen)
    dagitici = Dagitici(bilinen)
    baslangic_t = ilk_olcum.t + p.mission.start_delay
    son_kontrol_t = ilk_olcum.t
    gercek_hatalar: list[float] = []
    olculen_hatalar: list[float] = []
    rotadan_cikti = False
    itki_doyumu = False
    tepe_istenen_itki = 0.0
    denetleyici_tamam = False
    tamam = False

    while True:
        olcum = tekne.olcum()
        eta, nu = _olculen_durum(olcum)
        yerel_t = olcum.t - baslangic_t
        ref = ornekle(noktalar, yerel_t)
        dt = max(0.0, olcum.t - son_kontrol_t)
        tau = pid.hesapla(eta, nu, ref, dt)
        komut = dagitici.dagit(tau)
        istenen_tepe = max(abs(komut[0]), abs(komut[2]))
        tepe_istenen_itki = max(tepe_istenen_itki, istenen_tepe)

        if not itki_doyumu and istenen_tepe > p.thrusters.max_thrust:
            sim.olay(
                "itki_doyumu",
                f"istenen itki {istenen_tepe:.1f} N, "
                f"gerçek sınır {p.thrusters.max_thrust:.1f} N",
            )
            itki_doyumu = True

        tekne.komut(*komut)
        son_kontrol_t = olcum.t

        if yerel_t >= 0.0:
            olculen_hata = float(np.linalg.norm(eta[:2] - ref.eta[:2]))
            gercek_hata = float(np.linalg.norm(sim.eta[:2] - ref.eta[:2]))
            olculen_hatalar.append(olculen_hata)
            gercek_hatalar.append(gercek_hata)
            if not rotadan_cikti and gercek_hata > p.mission.off_course_m:
                sim.olay(
                    "rotadan_cikti",
                    f"gerçek konum hatası {gercek_hata:.2f} m, eşik {p.mission.off_course_m:.2f} m",
                )
                rotadan_cikti = True

        sure_doldu = yerel_t >= noktalar[-1].t
        if sure_doldu:
            konum_hatasi = float(np.linalg.norm(eta[:2] - noktalar[-1].eta[:2]))
            yon_hatasi = abs(wrap(float(eta[2] - noktalar[-1].eta[2])))
            if (
                konum_hatasi <= p.mission.position_tolerance
                and yon_hatasi <= math.radians(p.mission.heading_tolerance_deg)
            ):
                sim.olay(
                    "gorev_tamam",
                    f"konum hatası {konum_hatasi:.3f} m, yön hatası {math.degrees(yon_hatasi):.2f}°",
                )
                denetleyici_tamam = True
                gercek_konum_hatasi = float(
                    np.linalg.norm(sim.eta[:2] - noktalar[-1].eta[:2])
                )
                gercek_yon_hatasi = abs(wrap(float(sim.eta[2] - noktalar[-1].eta[2])))
                tamam = (
                    gercek_konum_hatasi <= p.mission.position_tolerance
                    and gercek_yon_hatasi <= math.radians(p.mission.heading_tolerance_deg)
                )
                break
            if yerel_t > noktalar[-1].t + p.mission.timeout_margin:
                sim.olay(
                    "zaman_asimi",
                    f"konum hatası {konum_hatasi:.3f} m, yön hatası {math.degrees(yon_hatasi):.2f}°",
                )
                break

        tekne.bekle()

    bitis_hatasi = float(np.linalg.norm(sim.eta[:2] - noktalar[-1].eta[:2]))
    gercek_yon_hatasi = abs(wrap(float(sim.eta[2] - noktalar[-1].eta[2])))
    gercek_hata_dizisi = np.asarray(gercek_hatalar, dtype=float)
    olculen_hata_dizisi = np.asarray(olculen_hatalar, dtype=float)
    return {
        "tamam": tamam,
        "denetleyici_tamam": denetleyici_tamam,
        "sure_s": float(sim.t),
        "rms_m": (
            float(np.sqrt(np.mean(gercek_hata_dizisi**2))) if gercek_hata_dizisi.size else 0.0
        ),
        "max_m": float(np.max(gercek_hata_dizisi)) if gercek_hata_dizisi.size else 0.0,
        "olculen_rms_m": (
            float(np.sqrt(np.mean(olculen_hata_dizisi**2))) if olculen_hata_dizisi.size else 0.0
        ),
        "olculen_max_m": (
            float(np.max(olculen_hata_dizisi)) if olculen_hata_dizisi.size else 0.0
        ),
        "bitis_hatasi_m": float(bitis_hatasi),
        "gercek_yon_hatasi_deg": math.degrees(gercek_yon_hatasi),
        "tepe_istenen_itki_n": float(tepe_istenen_itki),
        "olaylar": list(sim.events),
    }


def ayarla(ayar: str, deger: float) -> TwinParams:
    """Yeni parametrelerde ``grup.alan`` ya da ``timestep`` değerini değiştir.

    Bilinmeyen veya alt grup olmayan yollar sessizce yok sayılmaz; ayar adını
    içeren bir :class:`ValueError` oluşturur.
    """

    if not math.isfinite(deger):
        raise ValueError(f"ayar değeri sonlu olmalıdır: {ayar}")
    p = TwinParams()
    if ayar == "timestep":
        p.timestep = float(deger)
        return p
    parcalar = ayar.split(".")
    if len(parcalar) != 2:
        raise ValueError(f"bilinmeyen ayar: {ayar}")
    grup, alan = parcalar
    if not hasattr(p, grup):
        raise ValueError(f"bilinmeyen ayar: {ayar}")
    hedef = getattr(p, grup)
    if not is_dataclass(hedef) or not hasattr(hedef, alan):
        raise ValueError(f"bilinmeyen ayar: {ayar}")
    eski = getattr(hedef, alan)
    if not isinstance(eski, (int, float)) or isinstance(eski, bool):
        raise ValueError(f"sayısal olmayan ayar taranamaz: {ayar}")
    setattr(hedef, alan, float(deger))
    return p


def tara(ayar: str, degerler, tohum_sayisi: int = 5) -> list[dict]:
    """Her değeri ``0..tohum_sayisi-1`` tohumlarıyla koşup ortalama metrikleri döndür."""

    if tohum_sayisi <= 0:
        raise ValueError("tohum_sayisi pozitif olmalıdır")
    satirlar: list[dict] = []
    denetleyici_ayari = ayar.startswith("controller.") or ayar.startswith("planner.")
    for deger in degerler:
        gercek = ayarla(ayar, float(deger))
        bilinen = ayarla(ayar, float(deger)) if denetleyici_ayari else TwinParams()
        kosular = [kos(gercek, tohum, bilinen) for tohum in range(tohum_sayisi)]
        satirlar.append(
            {
                "deger": float(deger),
                "basari_orani": sum(r["tamam"] for r in kosular) / tohum_sayisi,
                "denetleyici_basari_orani": sum(
                    r["denetleyici_tamam"] for r in kosular
                )
                / tohum_sayisi,
                "rms_m": float(np.mean([r["rms_m"] for r in kosular])),
                "max_m": float(np.mean([r["max_m"] for r in kosular])),
                "olculen_rms_m": float(np.mean([r["olculen_rms_m"] for r in kosular])),
                "olculen_max_m": float(np.mean([r["olculen_max_m"] for r in kosular])),
                "tepe_istenen_itki_n": float(
                    np.max([r["tepe_istenen_itki_n"] for r in kosular])
                ),
                "itki_doyumu_orani": sum(
                    any(o.kind == "itki_doyumu" for o in r["olaylar"]) for r in kosular
                )
                / tohum_sayisi,
                "sure_s": float(np.mean([r["sure_s"] for r in kosular])),
            }
        )
    return satirlar


def _tablo(ayar: str, satirlar: list[dict], tohum_sayisi: int) -> str:
    satir = [
        f"`{ayar}` — her değer {tohum_sayisi} tohum",
        "",
        "| Değer | Denetleyici tamam [%] | Gerçek tamam [%] | Gerçek RMS [m] | Gerçek en büyük [m] | Ölçülen RMS [m] | Ölçülen en büyük [m] | Tepe istenen itki [N] | İtki doyumu [%] | Süre [s] |",
        "|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|",
    ]
    for s in satirlar:
        satir.append(
            f"| {s['deger']:g} | {100.0 * s['denetleyici_basari_orani']:.0f} | "
            f"{100.0 * s['basari_orani']:.0f} | {s['rms_m']:.3f} | "
            f"{s['max_m']:.3f} | {s['olculen_rms_m']:.3f} | {s['olculen_max_m']:.3f} | "
            f"{s['tepe_istenen_itki_n']:.1f} | {100.0 * s['itki_doyumu_orani']:.0f} | "
            f"{s['sure_s']:.2f} |"
        )
    return "\n".join(satir)


def _grafik(ayar: str, satirlar: list[dict], yol: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    x = [s["deger"] for s in satirlar]
    fig, ax_hata = plt.subplots(figsize=(6.4, 3.8), dpi=120)
    ax_hata.plot(x, [s["rms_m"] for s in satirlar], "o-", label="RMS hata [m]")
    ax_hata.plot(x, [s["max_m"] for s in satirlar], "s-", label="en büyük hata [m]")
    ax_hata.set_xlabel(ayar)
    ax_hata.set_ylabel("Konum hatası [m]")
    ax_hata.grid(alpha=0.3)
    ax_basari = ax_hata.twinx()
    ax_basari.plot(
        x,
        [100.0 * s["basari_orani"] for s in satirlar],
        "^-",
        color="#2a6fdb",
        label="başarı [%]",
    )
    ax_basari.set_ylim(-5.0, 105.0)
    ax_basari.set_ylabel("Başarı [%]", color="#2a6fdb")
    cizgiler = ax_hata.get_lines() + ax_basari.get_lines()
    ax_hata.legend(cizgiler, [c.get_label() for c in cizgiler], loc="best")
    fig.tight_layout()
    fig.savefig(yol)
    plt.close(fig)


def _gorev_ozeti(r: dict) -> str:
    satirlar = [
        f"Denetleyici tamam: {'evet' if r['denetleyici_tamam'] else 'hayır'}",
        f"Gerçek tamam: {'evet' if r['tamam'] else 'hayır'}",
        f"Süre: {r['sure_s']:.2f} s",
        f"Gerçek RMS konum hatası: {r['rms_m']:.3f} m",
        f"Gerçek en büyük konum hatası: {r['max_m']:.3f} m",
        f"Ölçülen RMS konum hatası: {r['olculen_rms_m']:.3f} m",
        f"Ölçülen en büyük konum hatası: {r['olculen_max_m']:.3f} m",
        f"Gerçek bitiş konum hatası: {r['bitis_hatasi_m']:.3f} m",
        f"Gerçek bitiş yön hatası: {r['gercek_yon_hatasi_deg']:.2f}°",
        f"İstenen tepe motor itkisi: {r['tepe_istenen_itki_n']:.1f} N",
        "Olaylar:",
    ]
    satirlar.extend(f"- {o.t:.2f} s: {o.kind} — {o.neden}" for o in r["olaylar"])
    return "\n".join(satirlar)


def main(argv: list[str] | None = None) -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--ayar", help="taranacak grup.alan ya da timestep")
    parser.add_argument("--degerler", nargs="+", type=float, help="taranacak sayısal değerler")
    parser.add_argument("--tohum", type=int, default=5, help="her değer için tohum sayısı (varsayılan: 5)")
    parser.add_argument("--gorev", action="store_true", help="tek nominal görevi koştur ve olayları yaz")
    args = parser.parse_args(argv)

    if args.ayar is not None:
        if not args.degerler:
            parser.error("--ayar ile --degerler birlikte verilmeli")
        ayarla(args.ayar, args.degerler[0])
    if args.gorev:
        if args.ayar is not None or args.degerler is not None:
            parser.error("--gorev, --ayar/--degerler ile birlikte kullanılamaz")
        print(_gorev_ozeti(kos(TwinParams())))
        return
    if not args.ayar or not args.degerler:
        parser.error("--ayar ve --degerler ya da --gorev verilmeli")

    satirlar = tara(args.ayar, args.degerler, args.tohum)
    tablo = _tablo(args.ayar, satirlar, args.tohum)
    cikti = Path(__file__).resolve().parent.parent / "cikti" / "tekne"
    cikti.mkdir(parents=True, exist_ok=True)
    (cikti / f"{args.ayar}.md").write_text(tablo + "\n", encoding="utf-8")
    _grafik(args.ayar, satirlar, cikti / f"{args.ayar}.png")
    print(tablo)
    print(f"\nÇıktı: {cikti / args.ayar}.{{md,png}}")


if __name__ == "__main__":
    main()
