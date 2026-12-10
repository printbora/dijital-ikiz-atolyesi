import math
import re

import pytest

from tekne.deney import ayarla, main, tara


def test_ayarla():
    assert ayarla("vessel.mass", 250).vessel.mass == 250


@pytest.mark.parametrize("ad", ["vessel.kutle", "yok.alan", "vessel", "timestep.real"])
def test_bilinmeyen_ayar(ad):
    with pytest.raises(ValueError, match=ad):
        ayarla(ad, 1)


def test_tara_satirlari():
    s = tara("env.current_speed", [0.0, 10.0], tohum_sayisi=1)
    assert [x["deger"] for x in s] == [0.0, 10.0]
    assert s[0]["basari_orani"] == 1.0 and s[1]["basari_orani"] == 0.0
    assert s[0]["denetleyici_basari_orani"] == 1.0
    assert {
        "olculen_rms_m",
        "olculen_max_m",
        "tepe_istenen_itki_n",
        "itki_doyumu_orani",
    } <= s[0].keys()


def test_dogrulama_gercek_ve_olculen_gorev_hatalarini_raporlar():
    from tekne.dogrulama import sonuclar

    satirlar = sonuclar()
    adlar = {satir.deney for satir in satirlar}
    assert "görev: gerçek RMS konum hatası" in adlar
    assert "görev: ölçülen RMS konum hatası" in adlar
    assert "görev: gerçek en büyük konum hatası" in adlar
    assert "görev: ölçülen en büyük konum hatası" in adlar
    sure = next(s for s in satirlar if s.deney == "görev süresi (planlayıcı kontrolü)")
    assert sure.vrx == pytest.approx(61.14)
    assert sure.ikiz == pytest.approx(61.17, abs=0.02)


def test_gorev_bilinmeyen_ayari_yok_saymaz():
    ad = "olmayan.alan"
    with pytest.raises(ValueError, match=re.escape(ad)):
        main(["--gorev", "--ayar", ad, "--degerler", "1"])


@pytest.mark.parametrize("deger", [math.nan, math.inf, -math.inf])
def test_sonlu_olmayan_ayar_reddedilir(deger):
    with pytest.raises(ValueError, match="env.current_speed"):
        ayarla("env.current_speed", deger)
