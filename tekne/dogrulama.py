"""Basit tekne ikizini kaydedilmiş VRX sonuçlarıyla sayısal olarak karşılaştır."""

from dataclasses import dataclass
import math

import numpy as np

from .denetleyici import Dagitici
from .deney import kos
from .params import TwinParams
from .sim import TekneSim


@dataclass(frozen=True)
class DogrulamaSatiri:
    deney: str
    birim: str
    vrx: float
    ikiz: float

    @property
    def fark_yuzde(self) -> float:
        return 100.0 * (self.ikiz - self.vrx) / self.vrx


def _alti_saniye(sim: TekneSim, komut: tuple[float, float, float, float]) -> None:
    sim.komut(*komut)
    for _ in range(round(6.0 / sim.p.timestep)):
        sim.adim()


def sonuclar() -> list[DogrulamaSatiri]:
    """Planın üç 6 s basamağını ve nominal waypoint görevini koştur."""

    p = TwinParams()

    iki_motor = TekneSim(p)
    _alti_saniye(iki_motor, (500.0, 0.0, 500.0, 0.0))

    x_sim = TekneSim(TwinParams())
    x_komut = Dagitici(TwinParams()).dagit(np.array((500.0, 0.0, 0.0)))
    _alti_saniye(x_sim, x_komut)

    n_sim = TekneSim(TwinParams())
    n_komut = Dagitici(TwinParams()).dagit(np.array((0.0, 0.0, 600.0)))
    _alti_saniye(n_sim, n_komut)

    gorev = kos(TwinParams())
    vrx_yorunge_baslangici = 7.10  # [s], VRX görev kaydı
    ikiz_ilk_olcum = math.ceil((1.0 / p.sensors.imu_hz) / p.timestep) * p.timestep
    ikiz_yorunge_baslangici = ikiz_ilk_olcum + p.mission.start_delay
    return [
        DogrulamaSatiri("iki motor: ileri konum", "m", 13.35, float(iki_motor.eta[0])),
        DogrulamaSatiri("X kuvveti: ileri konum", "m", 8.04, float(x_sim.eta[0])),
        DogrulamaSatiri("N momenti: yön", "rad", 2.472, float(n_sim.eta[2])),
        DogrulamaSatiri("görev: gerçek RMS konum hatası", "m", 0.322, gorev["rms_m"]),
        DogrulamaSatiri("görev: ölçülen RMS konum hatası", "m", 0.322, gorev["olculen_rms_m"]),
        DogrulamaSatiri(
            "görev: gerçek en büyük konum hatası", "m", 0.731, gorev["max_m"]
        ),
        DogrulamaSatiri(
            "görev: ölçülen en büyük konum hatası", "m", 0.731, gorev["olculen_max_m"]
        ),
        DogrulamaSatiri(
            "görev süresi (planlayıcı kontrolü)",
            "s",
            68.24 - vrx_yorunge_baslangici,
            gorev["sure_s"] - ikiz_yorunge_baslangici,
        ),
    ]


def tablo(satirlar: list[DogrulamaSatiri]) -> str:
    """Doğrulama satırlarını Markdown tabloya dönüştür."""

    cikti = [
        "| Deney | VRX | İkiz | Fark [%] |",
        "|---|---:|---:|---:|",
    ]
    for s in satirlar:
        cikti.append(
            f"| {s.deney} | {s.vrx:.3f} {s.birim} | {s.ikiz:.3f} {s.birim} | {s.fark_yuzde:+.1f} |"
        )
    return "\n".join(cikti)


def main() -> None:
    print(tablo(sonuclar()))


if __name__ == "__main__":
    main()
