import math
import signal

import numpy as np
import pytest

from tekne.params import TwinParams
from tekne.sim import TekneSim


def kos(sim, sure, itki=0.0, aci=0.0):
    sim.komut(itki, aci, itki, aci)
    for _ in range(round(sure / sim.p.timestep)):
        sim.adim()


def test_komut_yoksa_durur():
    s = TekneSim(TwinParams())
    kos(s, 10)
    assert np.allclose(s.nu, 0) and np.allclose(s.eta[:2], 0)


def test_kararli_hiz():  # 100u + 150u² = 500
    s = TekneSim(TwinParams())
    kos(s, 60, itki=250)
    beklenen = (-100 + math.sqrt(100**2 + 4 * 150 * 500)) / 300
    assert s.nu[0] == pytest.approx(beklenen, rel=1e-3)


def test_pozitif_aci_saat_tersine_dondurur():  # kıçta sancağa kuvvet -> N < 0
    s = TekneSim(TwinParams())
    kos(s, 3, itki=200, aci=0.5)
    assert s.nu[2] < 0


def test_akinti_tekneyi_suruklar():
    p = TwinParams()
    p.env.current_speed = 0.5
    s = TekneSim(p)
    kos(s, 60)
    assert s.eta[1] > 5 and abs(s.eta[0]) < 1


def test_ayni_tohum_ayni_olcum():
    a, b = TekneSim(TwinParams(), 3), TekneSim(TwinParams(), 3)
    kos(a, 2, 100)
    kos(b, 2, 100)
    assert a.olcum() == b.olcum()


def test_gecersiz_kutle():
    p = TwinParams()
    p.vessel.mass = 0
    with pytest.raises(ValueError):
        TekneSim(p)


def test_sonlu_olmayan_sensor_hizi_reddedilir():
    p = TwinParams()
    p.sensors.gps_hz = math.inf

    def zaman_doldu(_isaret, _cerceve):
        raise TimeoutError("TekneSim sonlu olmayan sensör hızında takıldı")

    onceki = signal.signal(signal.SIGALRM, zaman_doldu)
    signal.setitimer(signal.ITIMER_REAL, 0.5)
    try:
        with pytest.raises(ValueError):
            TekneSim(p)
    finally:
        signal.setitimer(signal.ITIMER_REAL, 0.0)
        signal.signal(signal.SIGALRM, onceki)
