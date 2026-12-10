"""Denetleyiciyi simülasyonun yer gerçeğinden ayıran ortak tekne arayüzü."""

from .sim import Olcum, TekneSim


class SimTekne:
    """Denetleyiciye yalnız ölçüm, komut ve saat ilerletme olanağı verir."""

    def __init__(self, sim: TekneSim):
        self._sim = sim
        self._sonraki_imu = sim.t + 1.0 / sim.p.sensors.imu_hz

    def olcum(self) -> Olcum:
        return self._sim.olcum()

    def komut(self, sol_itki: float, sol_aci: float, sag_itki: float, sag_aci: float) -> None:
        self._sim.komut(sol_itki, sol_aci, sag_itki, sag_aci)

    def bekle(self) -> None:
        """Fiziği bir sonraki IMU örneği oluşana kadar ilerlet."""

        while self._sim.t + 1e-12 < self._sonraki_imu:
            self._sim.adim()
        while self._sonraki_imu <= self._sim.t + 1e-12:
            self._sonraki_imu += 1.0 / self._sim.p.sensors.imu_hz

