import pytest

from tekne.deney import kos
from tekne.params import TwinParams


def test_gorev_tamamlanir():
    r = kos(TwinParams())
    assert r["denetleyici_tamam"] and r["tamam"]
    assert r["bitis_hatasi_m"] <= 0.5 and r["gercek_yon_hatasi_deg"] <= 5.0
    assert r["max_m"] < 1.1


def test_hata_metrikleri_yer_gercegini_ve_olcumu_ayirir():
    p = TwinParams()
    p.sensors.gps_pos_sigma = 2.0
    r = kos(p, seed=0)
    assert r["olculen_rms_m"] > r["rms_m"] + 1.0
    assert r["olculen_max_m"] > r["max_m"] + 1.0


def test_olculen_tamam_gercek_kacirmayi_basari_saymaz():
    p = TwinParams()
    p.env.current_speed = 0.1
    r = kos(p, seed=0)
    assert r["denetleyici_tamam"] is True
    assert r["tamam"] is False
    assert r["bitis_hatasi_m"] > p.mission.position_tolerance


def test_istenen_tepe_itki_raporlanir():
    p = TwinParams()
    p.thrusters.max_thrust = 100.0
    r = kos(p, seed=0)
    assert r["tepe_istenen_itki_n"] > p.thrusters.max_thrust
    assert "itki_doyumu" in [olay.kind for olay in r["olaylar"]]


def test_belirlenimci():
    a, b = kos(TwinParams(), 1), kos(TwinParams(), 1)
    assert (a["rms_m"], a["sure_s"]) == (b["rms_m"], b["sure_s"])


def test_asiri_akinti_zaman_asimi():
    p = TwinParams()
    p.env.current_speed = 10.0
    r = kos(p)
    assert not r["tamam"]
    assert "zaman_asimi" in [o.kind for o in r["olaylar"]]


def test_zaman_adimi_yarilaninca_sonuc_ayni():
    p = TwinParams()
    p.timestep = 0.005
    assert kos(p)["rms_m"] == pytest.approx(kos(TwinParams())["rms_m"], rel=0.2)


def test_kos_gercek_gorev_tanimini_kullanir():
    p = TwinParams()
    p.mission.waypoints = ((0.0, 0.0, 0.0),)
    p.mission.start_heading = 0.0
    p.mission.start_delay = 0.0
    assert kos(p)["sure_s"] < 2.0
