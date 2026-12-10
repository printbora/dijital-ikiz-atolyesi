import math

import numpy as np
import pytest

from tekne.denetleyici import Dagitici, Nokta, PID, planla
from tekne.params import TwinParams


P = TwinParams()


def kuvvet(c):
    tau = np.zeros(3)
    motorlar = ((c[0], c[1], P.thrusters.left), (c[2], c[3], P.thrusters.right))
    for F, a, (x, y) in motorlar:
        fx, fy = F * math.cos(a), F * math.sin(a)
        tau += (fx, fy, x * fy - y * fx)
    return tau


@pytest.mark.parametrize("tau", [(500, 0, 0), (0, 400, 0), (0, 0, 600), (-300, 200, -100)])
def test_dagitim_istenen_kuvveti_verir(tau):
    assert kuvvet(Dagitici(P).dagit(np.array(tau, float))) == pytest.approx(tau, abs=1e-6)


def test_sifir_kuvvette_aci_korunur():
    d = Dagitici(P)
    once = d.dagit(np.array([0.0, 400.0, 0.0]))
    sonra = d.dagit(np.zeros(3))
    assert sonra == (0.0, once[1], 0.0, once[3])


def test_yorunge_waypointlerde_biter():
    n = planla(np.array([0.0, 0.0, P.mission.start_heading]), P)
    assert n[-1].eta == pytest.approx((20, 20, math.pi / 2), abs=1e-6)
    assert max(np.hypot(*q.nu[:2]) for q in n) <= P.planner.max_speed + 1e-9
    assert all(b.t > a.t for a, b in zip(n, n[1:]))


def test_yon_hatasi_kisa_yoldan():
    ref = Nokta(0, np.array([0, 0, math.radians(-175)]), np.zeros(3), np.zeros(3))
    tau = PID(P).hesapla(np.array([0, 0, math.radians(175)]), np.zeros(3), ref, 0.01)
    assert tau[2] > 0


def test_kazanclar():  # Kp = m ωₙ²
    ref = Nokta(0, np.array([1.0, 0, 0]), np.zeros(3), np.zeros(3))
    assert PID(P).hesapla(np.zeros(3), np.zeros(3), ref, 0.0)[0] == pytest.approx(180 * 0.3**2)


def test_sonlu_olmayan_waypoint_reddedilir():
    p = TwinParams()
    p.mission.waypoints = ((math.nan, math.nan, None),)
    with pytest.raises(ValueError, match="Waypoint 0"):
        planla(np.zeros(3), p)
