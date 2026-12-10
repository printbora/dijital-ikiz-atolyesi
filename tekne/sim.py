"""3 serbestlik dereceli WAM-V fiziği, motorları, sensörleri ve olayları."""

from dataclasses import dataclass
import math

import numpy as np

from .params import TwinParams


def wrap(a: float) -> float:
    """Açıyı ``[-pi, pi)`` aralığına sar."""

    return (a + math.pi) % (2.0 * math.pi) - math.pi


@dataclass(frozen=True)
class Olay:
    """Nedeniyle birlikte zaman damgalı simülasyon olayı."""

    t: float
    kind: str
    neden: str


@dataclass(frozen=True)
class Olcum:
    """Denetleyicinin gördüğü, son değeri tutulan GPS ve IMU ölçümü."""

    t: float
    kuzey: float
    dogu: float
    v_kuzey: float
    v_dogu: float
    yon: float
    donus_hizi: float


def _donus(psi: float) -> np.ndarray:
    """Gövde FRD düzleminden NED düzlemine dönüş matrisi."""

    c, s = math.cos(psi), math.sin(psi)
    return np.array(((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0)))


def _coriolis(kutle_kosegeni: np.ndarray, nu: np.ndarray) -> np.ndarray:
    """ME511 ``coriolisFromDiagonalMass`` fonksiyonunun doğrudan taşıması."""

    u, v, _ = nu
    mx, my, _ = kutle_kosegeni
    return np.array(((0.0, 0.0, -my * v), (0.0, 0.0, mx * u), (my * v, -mx * u, 0.0)))


class TekneSim:
    """Sabit akıntıdaki iki azimut motorlu WAM-V ikizi."""

    def __init__(self, p: TwinParams, seed: int = 0):
        self.p = p
        self._dogrula()
        self.t = 0.0
        self.eta = np.zeros(3, dtype=float)
        self.nu = np.zeros(3, dtype=float)
        self.events: list[Olay] = []

        iz = p.vessel.mass * p.vessel.radius_of_gyration**2
        self._rijit_kutle = np.array((p.vessel.mass, p.vessel.mass, iz), dtype=float)
        self._ek_kutle = np.asarray(p.vessel.added_mass, dtype=float)
        self._kutle = self._rijit_kutle + self._ek_kutle
        self._dogrusal_sonum = np.asarray(p.vessel.linear_damping, dtype=float)
        self._karesel_sonum = np.asarray(p.vessel.quadratic_damping, dtype=float)

        self._itki_komut = np.zeros(2, dtype=float)
        self._aci_komut = np.zeros(2, dtype=float)
        self._aci = np.zeros(2, dtype=float)
        self._rng = np.random.default_rng(seed)

        self._gps = np.zeros(4, dtype=float)
        self._imu = np.zeros(2, dtype=float)
        self._sonraki_gps = 0.0
        self._sonraki_imu = 0.0
        self._sensorleri_guncelle()

    def _dogrula(self) -> None:
        v = self.p.vessel
        if not math.isfinite(v.mass) or not v.mass > 0.0:
            raise ValueError("vessel.mass pozitif olmalıdır")
        if not math.isfinite(v.radius_of_gyration) or not v.radius_of_gyration > 0.0:
            raise ValueError("vessel.radius_of_gyration pozitif olmalıdır")
        for ad, degerler in (
            ("vessel.added_mass", v.added_mass),
            ("vessel.linear_damping", v.linear_damping),
            ("vessel.quadratic_damping", v.quadratic_damping),
        ):
            if len(degerler) != 3 or not all(x >= 0.0 and math.isfinite(x) for x in degerler):
                raise ValueError(f"{ad} üç sonlu, negatif olmayan değer içermelidir")
        if not math.isfinite(self.p.timestep) or not self.p.timestep > 0.0:
            raise ValueError("timestep pozitif olmalıdır")
        if not all(
            math.isfinite(x) and x > 0.0
            for x in (self.p.thrusters.max_thrust, self.p.thrusters.angle_rate)
        ):
            raise ValueError("motor itki ve açı hızı sınırları pozitif olmalıdır")
        if not all(
            math.isfinite(x) and x > 0.0 for x in (self.p.sensors.gps_hz, self.p.sensors.imu_hz)
        ):
            raise ValueError("sensör örnekleme hızları pozitif olmalıdır")
        if not all(
            math.isfinite(x) and x >= 0.0
            for x in (
                self.p.sensors.gps_pos_sigma,
                self.p.sensors.gps_vel_sigma,
                self.p.sensors.heading_sigma,
                self.p.sensors.gyro_sigma,
            )
        ):
            raise ValueError("sensör gürültü standart sapmaları sonlu ve negatif olmayan değer olmalıdır")

    def komut(self, sol_itki: float, sol_aci: float, sag_itki: float, sag_aci: float) -> None:
        """Motor itki ve açı komutlarını kaydet; itki fiziksel sınıra kırpılır."""

        sinir = self.p.thrusters.max_thrust
        self._itki_komut[:] = np.clip((sol_itki, sag_itki), -sinir, sinir)
        self._aci_komut[:] = (sol_aci, sag_aci)

    def _akinti_ned(self) -> np.ndarray:
        yon = math.radians(self.p.env.current_dir_deg)
        hiz = self.p.env.current_speed
        return np.array((hiz * math.cos(yon), hiz * math.sin(yon), 0.0))

    def _motor_momenti(self) -> np.ndarray:
        tau = np.zeros(3, dtype=float)
        konumlar = (self.p.thrusters.left, self.p.thrusters.right)
        for itki, aci, (x, y) in zip(self._itki_komut, self._aci, konumlar):
            fx, fy = itki * math.cos(aci), itki * math.sin(aci)
            tau += (fx, fy, x * fy - y * fx)
        return tau

    def _turev(self, durum: np.ndarray, tau: np.ndarray) -> np.ndarray:
        eta, nu = durum[:3], durum[3:]
        r = _donus(eta[2])
        nu_r = nu - r.T @ self._akinti_ned()
        sonum = (self._dogrusal_sonum + self._karesel_sonum * np.abs(nu_r)) * nu_r
        coriolis = _coriolis(self._rijit_kutle, nu) @ nu + _coriolis(self._ek_kutle, nu_r) @ nu_r
        nu_dot = (tau - coriolis - sonum) / self._kutle
        return np.concatenate((r @ nu, nu_dot))

    def adim(self) -> None:
        """Motor açılarını ilerlet ve fiziği bir ``timestep`` RK4 ile bütünle."""

        dt = self.p.timestep
        en_cok = self.p.thrusters.angle_rate * dt
        self._aci += np.clip(self._aci_komut - self._aci, -en_cok, en_cok)
        tau = self._motor_momenti()
        y = np.concatenate((self.eta, self.nu))
        k1 = self._turev(y, tau)
        k2 = self._turev(y + 0.5 * dt * k1, tau)
        k3 = self._turev(y + 0.5 * dt * k2, tau)
        k4 = self._turev(y + dt * k3, tau)
        y += dt * (k1 + 2.0 * k2 + 2.0 * k3 + k4) / 6.0
        y[2] = wrap(float(y[2]))
        self.eta[:] = y[:3]
        self.nu[:] = y[3:]
        self.t += dt
        self._sensorleri_guncelle()

    def _sensorleri_guncelle(self) -> None:
        eps = 1e-12
        if self.t + eps >= self._sonraki_gps:
            hiz_ned = (_donus(self.eta[2]) @ self.nu)[:2]
            self._gps[:2] = self.eta[:2] + self._rng.normal(0.0, self.p.sensors.gps_pos_sigma, 2)
            self._gps[2:] = hiz_ned + self._rng.normal(0.0, self.p.sensors.gps_vel_sigma, 2)
            while self._sonraki_gps <= self.t + eps:
                self._sonraki_gps += 1.0 / self.p.sensors.gps_hz
        if self.t + eps >= self._sonraki_imu:
            self._imu[0] = wrap(self.eta[2] + self._rng.normal(0.0, self.p.sensors.heading_sigma))
            self._imu[1] = self.nu[2] + self._rng.normal(0.0, self.p.sensors.gyro_sigma)
            while self._sonraki_imu <= self.t + eps:
                self._sonraki_imu += 1.0 / self.p.sensors.imu_hz

    def olcum(self) -> Olcum:
        """Son GPS ve IMU değerlerini yeni bir değiştirilemez ölçüm olarak döndür."""

        return Olcum(
            self.t,
            float(self._gps[0]),
            float(self._gps[1]),
            float(self._gps[2]),
            float(self._gps[3]),
            float(self._imu[0]),
            float(self._imu[1]),
        )

    def olay(self, kind: str, neden: str) -> None:
        """Aynı ad ve nedenle de olsa zaman damgalı bir olay ekle."""

        self.events.append(Olay(self.t, kind, neden))
