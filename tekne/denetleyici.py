"""Waypoint yörüngesi, PID ve iki azimut motoruna itki dağıtımı."""

from dataclasses import dataclass
import bisect
import math

import numpy as np

from .params import TwinParams
from .sim import wrap


@dataclass(frozen=True)
class Nokta:
    """Zaman damgalı yörünge konumu, gövde hızı ve ivmesi."""

    t: float
    eta: np.ndarray
    nu: np.ndarray
    nu_dot: np.ndarray


def _donus(psi: float) -> np.ndarray:
    c, s = math.cos(psi), math.sin(psi)
    return np.array(((c, -s, 0.0), (s, c, 0.0), (0.0, 0.0, 1.0)))


@dataclass(frozen=True)
class _ProfilOrnegi:
    konum: float = 0.0
    hiz: float = 0.0
    ivme: float = 0.0


class _YamukProfil:
    """ME511 ``TrapezoidalProfile`` sınıfının saf Python karşılığı."""

    def __init__(self, mesafe: float, azami_hiz: float, azami_ivme: float):
        if not azami_hiz > 0.0 or not azami_ivme > 0.0:
            raise ValueError("Hız ve ivme sınırları pozitif olmalıdır")
        self._yon = -1.0 if mesafe < 0.0 else 1.0
        self._mesafe = abs(mesafe)
        self._ivme = azami_ivme
        self._tepe_hiz = 0.0
        self._ivme_suresi = 0.0
        self._seyir_suresi = 0.0
        if self._mesafe > 0.0:
            self._tepe_hiz = min(azami_hiz, math.sqrt(self._mesafe * azami_ivme))
            self._ivme_suresi = self._tepe_hiz / azami_ivme
            self._seyir_suresi = max(0.0, self._mesafe / self._tepe_hiz - self._ivme_suresi)

    @property
    def sure(self) -> float:
        return 2.0 * self._ivme_suresi + self._seyir_suresi

    def ornek(self, t: float) -> _ProfilOrnegi:
        if t <= 0.0:
            return _ProfilOrnegi()
        if t >= self.sure:
            return _ProfilOrnegi(self._yon * self._mesafe)
        if t < self._ivme_suresi:
            konum = 0.5 * self._ivme * t * t
            hiz = self._ivme * t
            ivme = self._ivme
        elif t < self._ivme_suresi + self._seyir_suresi:
            konum = (
                0.5 * self._ivme * self._ivme_suresi**2
                + self._tepe_hiz * (t - self._ivme_suresi)
            )
            hiz = self._tepe_hiz
            ivme = 0.0
        else:
            kalan = self.sure - t
            konum = self._mesafe - 0.5 * self._ivme * kalan * kalan
            hiz = self._ivme * kalan
            ivme = -self._ivme
        return _ProfilOrnegi(self._yon * konum, self._yon * hiz, self._yon * ivme)


def _ornekleri_ekle(noktalar: list[Nokta], sure: float, sample_dt: float, nokta_yap) -> None:
    if sure <= 0.0:
        return
    baslangic = noktalar[-1].t
    k = 1
    while k * sample_dt < sure - 1e-9:
        yerel_t = k * sample_dt
        q = nokta_yap(yerel_t)
        noktalar.append(Nokta(baslangic + yerel_t, q.eta, q.nu, q.nu_dot))
        k += 1
    q = nokta_yap(sure)
    noktalar.append(Nokta(baslangic + sure, q.eta, q.nu, q.nu_dot))


def planla(baslangic_eta: np.ndarray, p: TwinParams) -> list[Nokta]:
    """Waypointleri yerinde dönüş ve doğrusal yamuk profillerle birleştir."""

    if len(baslangic_eta) != 3 or not np.all(np.isfinite(baslangic_eta)):
        raise ValueError("Başlangıç pozu üç sonlu değer içermelidir")
    pp = p.planner
    if not all(
        x > 0.0
        for x in (pp.sample_dt, pp.max_speed, pp.max_acceleration, pp.max_yaw_rate, pp.max_yaw_acceleration)
    ):
        raise ValueError("Planlayıcı zaman, hız ve ivme sınırları pozitif olmalıdır")
    if pp.min_segment_length < 0.0 or pp.min_turn_angle < 0.0:
        raise ValueError("Planlayıcı eşikleri negatif olamaz")
    if not p.mission.waypoints:
        raise ValueError("Görev en az bir waypoint içermelidir")

    pose = np.asarray(baslangic_eta, dtype=float).copy()
    pose[2] = wrap(float(pose[2]))
    noktalar = [Nokta(0.0, pose.copy(), np.zeros(3), np.zeros(3))]

    def don(hedef_yon: float) -> None:
        baslangic_yon = float(pose[2])
        donus = wrap(hedef_yon - baslangic_yon)
        if abs(donus) < pp.min_turn_angle:
            return
        profil = _YamukProfil(donus, pp.max_yaw_rate, pp.max_yaw_acceleration)
        konum = pose[:2].copy()

        def yap(t: float) -> Nokta:
            s = profil.ornek(t)
            eta = np.array((konum[0], konum[1], wrap(baslangic_yon + s.konum)))
            return Nokta(0.0, eta, np.array((0.0, 0.0, s.hiz)), np.array((0.0, 0.0, s.ivme)))

        _ornekleri_ekle(noktalar, profil.sure, pp.sample_dt, yap)
        pose[2] = wrap(baslangic_yon + donus)

    def otele(hedef: np.ndarray) -> None:
        baslangic = pose[:2].copy()
        fark = hedef - baslangic
        uzunluk = float(np.linalg.norm(fark))
        yon = fark / uzunluk
        baslik = float(pose[2])
        profil = _YamukProfil(uzunluk, pp.max_speed, pp.max_acceleration)

        def yap(t: float) -> Nokta:
            s = profil.ornek(t)
            konum = baslangic + s.konum * yon
            eta = np.array((konum[0], konum[1], baslik))
            return Nokta(0.0, eta, np.array((s.hiz, 0.0, 0.0)), np.array((s.ivme, 0.0, 0.0)))

        _ornekleri_ekle(noktalar, profil.sure, pp.sample_dt, yap)
        pose[:2] = hedef

    for waypoint_no, (kuzey, dogu, yon_deg) in enumerate(p.mission.waypoints):
        if not math.isfinite(kuzey) or not math.isfinite(dogu) or (
            yon_deg is not None and not math.isfinite(yon_deg)
        ):
            raise ValueError(f"Waypoint {waypoint_no} sonlu değil (NaN/Inf)")
        hedef = np.array((kuzey, dogu), dtype=float)
        fark = hedef - pose[:2]
        if np.linalg.norm(fark) >= pp.min_segment_length:
            don(math.atan2(float(fark[1]), float(fark[0])))
            otele(hedef)
        if yon_deg is not None:
            don(math.radians(yon_deg))
    return noktalar


def ornekle(noktalar: list[Nokta], t: float) -> Nokta:
    """Yörüngeyi zamanda doğrusal, yönde kısa yol üzerinden örnekle."""

    if not noktalar:
        raise ValueError("Yörünge en az bir nokta içermelidir")
    if t <= noktalar[0].t:
        return noktalar[0]
    if t >= noktalar[-1].t:
        return noktalar[-1]
    zamanlar = [q.t for q in noktalar]
    ust = bisect.bisect_right(zamanlar, t)
    a, b = noktalar[ust - 1], noktalar[ust]
    f = (t - a.t) / (b.t - a.t)
    eta = a.eta + f * (b.eta - a.eta)
    eta[2] = wrap(float(a.eta[2] + f * wrap(float(b.eta[2] - a.eta[2]))))
    return Nokta(
        a.t + f * (b.t - a.t),
        eta,
        a.nu + f * (b.nu - a.nu),
        a.nu_dot + f * (b.nu_dot - a.nu_dot),
    )


def _coriolis(kutle_kosegeni: np.ndarray, nu: np.ndarray) -> np.ndarray:
    u, v, _ = nu
    mx, my, _ = kutle_kosegeni
    return np.array(((0.0, 0.0, -my * v), (0.0, 0.0, mx * u), (my * v, -mx * u, 0.0)))


class PID:
    """Nominal model tabanlı PID ve ters dinamik ileri beslemesi."""

    def __init__(self, nominal: TwinParams):
        self.p = nominal
        iz = nominal.vessel.mass * nominal.vessel.radius_of_gyration**2
        self._rijit = np.array((nominal.vessel.mass, nominal.vessel.mass, iz), dtype=float)
        self._ek = np.asarray(nominal.vessel.added_mass, dtype=float)
        self._atalet = self._rijit + self._ek
        omega = np.asarray(nominal.controller.natural_frequency, dtype=float)
        zeta = np.asarray(nominal.controller.damping_ratio, dtype=float)
        ti = np.asarray(nominal.controller.integral_time, dtype=float)
        if np.any(omega <= 0.0) or np.any(zeta < 0.0):
            raise ValueError("PID doğal frekansı pozitif, sönüm oranı negatif olmayan değer olmalıdır")
        self._kp = self._atalet * omega**2
        self._kd = 2.0 * zeta * self._atalet * omega
        self._ki = np.divide(self._kp, ti, out=np.zeros(3), where=ti > 0.0)
        self._integral = np.zeros(3)

    def hesapla(self, eta: np.ndarray, nu: np.ndarray, ref: Nokta, dt: float) -> np.ndarray:
        """Gövde FRD'de toplam istenen ``(X, Y, N)`` kuvvetini hesapla."""

        govde_nedden = _donus(float(eta[2])).T
        hata_ned = ref.eta - eta
        hata_ned = np.asarray(hata_ned, dtype=float).copy()
        hata_ned[2] = wrap(float(hata_ned[2]))
        konum_hatasi = govde_nedden @ hata_ned

        govde_referanstan = govde_nedden @ _donus(float(ref.eta[2]))
        ref_nu = govde_referanstan @ ref.nu
        ref_nu_dot = govde_referanstan @ ref.nu_dot
        hiz_hatasi = ref_nu - nu

        dogrusal = np.asarray(self.p.vessel.linear_damping, dtype=float)
        karesel = np.asarray(self.p.vessel.quadratic_damping, dtype=float)
        sonum = (dogrusal + karesel * np.abs(ref_nu)) * ref_nu
        ileri = self._atalet * ref_nu_dot + sonum
        ileri += (_coriolis(self._rijit, nu) + _coriolis(self._ek, nu)) @ nu

        sonraki_integral = self._integral.copy()
        if dt > 0.0:
            sonraki_integral += konum_hatasi * dt
        limits = np.asarray(self.p.controller.force_limits, dtype=float)
        doymamis = ileri + self._kp * konum_hatasi + self._kd * hiz_hatasi + self._ki * sonraki_integral
        doygun = np.abs(doymamis) > limits
        sonraki_integral[doygun] = self._integral[doygun]
        self._integral = sonraki_integral
        tau = ileri + self._kp * konum_hatasi + self._kd * hiz_hatasi + self._ki * self._integral
        return np.clip(tau, -limits, limits)


class Dagitici:
    """Toplam gövde kuvvetini iki azimut motorunun itki ve açısına dönüştür."""

    _ACI_SINIRI = 0.75 * math.pi  # [rad], ME511 thrust_allocator.cpp

    def __init__(self, nominal: TwinParams):
        self.p = nominal
        sol, sag = nominal.thrusters.left, nominal.thrusters.right
        b = np.array(
            (
                (1.0, 0.0, 1.0, 0.0),
                (0.0, 1.0, 0.0, 1.0),
                (-sol[1], sol[0], -sag[1], sag[0]),
            )
        )
        self._ters = b.T @ np.linalg.inv(b @ b.T)
        self._onceki_aci = np.zeros(2)

    def _katla(self, itki: float, aci: float, onceki: float) -> tuple[float, float]:
        en_iyi: tuple[float, float] | None = None
        en_kisa = math.inf
        for kayma in (-1, 0, 1):
            aday = aci + kayma * math.pi
            if abs(aday) > self._ACI_SINIRI:
                continue
            uzaklik = abs(aday - onceki)
            if uzaklik < en_kisa:
                en_kisa = uzaklik
                en_iyi = (itki if kayma == 0 else -itki, aday)
        if en_iyi is None:
            raise RuntimeError("Eşdeğer motor açısı bulunamadı")
        return en_iyi

    def dagit(self, tau: np.ndarray) -> tuple[float, float, float, float]:
        """``tau`` için ``(sol_itki, sol_açı, sağ_itki, sağ_açı)`` döndür."""

        tau = np.asarray(tau, dtype=float)
        if np.linalg.norm(tau) < self.p.controller.zero_wrench_threshold:
            return (0.0, float(self._onceki_aci[0]), 0.0, float(self._onceki_aci[1]))
        f = self._ters @ tau
        komutlar: list[tuple[float, float]] = []
        for i in range(2):
            fx, fy = float(f[2 * i]), float(f[2 * i + 1])
            if math.hypot(fx, fy) < self.p.controller.angle_hold_thrust:
                aci = float(self._onceki_aci[i])
                komutlar.append((fx * math.cos(aci) + fy * math.sin(aci), aci))
            else:
                komutlar.append(self._katla(math.hypot(fx, fy), math.atan2(fy, fx), self._onceki_aci[i]))
        tepe = max(abs(komutlar[0][0]), abs(komutlar[1][0]))
        if tepe > self.p.thrusters.max_thrust:
            olcek = self.p.thrusters.max_thrust / tepe
            komutlar = [(itki * olcek, aci) for itki, aci in komutlar]
        self._onceki_aci[:] = (komutlar[0][1], komutlar[1][1])
        return (
            float(komutlar[0][0]),
            float(komutlar[0][1]),
            float(komutlar[1][0]),
            float(komutlar[1][1]),
        )
