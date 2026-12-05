#!/usr/bin/env python3
"""README'deki GIF'leri üretir (belgeler/*.gif).

  python3 belgeler/gif_uret.py                 # bolum + kamera + deney (ekran gerekmez)
  python3 belgeler/gif_uret.py panel           # elle kontrol paneli (EKRAN gerekir, panel birkaç saniye açılır)
  python3 belgeler/gif_uret.py bolum kamera    # yalnız seçilenler
"""
from __future__ import annotations

import subprocess
import sys
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont

BURASI = Path(__file__).resolve().parent
sys.path.insert(0, str(BURASI.parent / "ornekler"))

OLAY_TR = {"grasp": "tuttu", "release": "bıraktı", "delivered": "TESLİM", "wrong_bin": "yanlış kutu",
           "dropped": "düşürdü", "fell_off_belt": "banttan düştü", "crushed": "EZDİ", "knocked": "çarptı",
           "no_seal": "vakum tutmadı", "alarm": "ALARM"}


def yazi_tipi(boy):
    try:
        from matplotlib import font_manager
        return ImageFont.truetype(font_manager.findfont("DejaVu Sans"), boy)
    except Exception:
        return ImageFont.load_default()


def etiket(dizi, ust="", alt="", boy=18):
    im = Image.fromarray(dizi).convert("RGB")
    d = ImageDraw.Draw(im)
    f = yazi_tipi(boy)
    for metin, y in ((ust, 6), (alt, im.height - boy - 10)):
        if metin:
            w = d.textlength(metin, font=f)
            d.rectangle((4, y - 2, 12 + w, y + boy + 4), fill=(0, 0, 0))
            d.text((8, y), metin, fill=(255, 255, 255), font=f)
    return np.asarray(im)


def gif_kaydet(kareler, yol, en=480, ms=200, renk=256):
    ims = []
    for k in kareler:
        im = Image.fromarray(k).convert("RGB")
        ims.append(im.resize((en, int(im.height * en / im.width)), Image.LANCZOS))
    q = [im.quantize(renk, method=Image.FASTOCTREE, dither=0) for im in ims]   # kare başına palet: renkler doğru kalır
    q[0].save(yol, save_all=True, append_images=q[1:], duration=ms, loop=0, optimize=True)
    print(f"{yol.name}: {len(q)} kare, {yol.stat().st_size // 1024} KB")


def son_olay(tw, gecen=2.5):
    e = [e for e in tw.events if tw.t - e.t < gecen and e.kind not in ("release",)]
    return f"{OLAY_TR.get(e[-1].kind, e[-1].kind)}" if e else ""


def bolum_ve_kamera(hangileri):
    import kosu
    yakin, kamera, son = [], [], [-1.0]

    def kare(tw):
        if tw.t - son[0] < 0.2 or tw.t < 6.0:              # ilk 6 s: küp henüz bantın başında
            return
        son[0] = tw.t
        olay = son_olay(tw)
        if "bolum" in hangileri:
            yakin.append(etiket(tw.camera(depth=False, camera="yakin")[0], f"t = {tw.t:4.1f} s", olay))
        if "kamera" in hangileri and len(kamera) < 75:
            rgb, d = tw.camera(depth=True)
            g = d.astype(float)
            ok = g > 0
            lo, hi = np.percentile(g[ok], [2, 98])
            g = np.clip((g - lo) / max(1.0, hi - lo), 0, 1)
            der = (np.stack([g, 1 - np.abs(g - 0.5) * 2, 1 - g], -1) * 220).astype(np.uint8)
            der[~ok] = 255
            kamera.append(np.hstack([etiket(rgb, "D435 renk"), etiket(der, "hizalı derinlik (beyaz = veri yok)")]))

    kosu.bolum(seed=0, sure=26.0, kare_cb=kare)
    if yakin:
        gif_kaydet(yakin, BURASI / "bolum.gif", en=480, ms=200)
    if kamera:
        gif_kaydet(kamera, BURASI / "kamera.gif", en=720, ms=200)


def deney():
    import kosu
    from cell.api import perturb_camera
    sutun = {}
    for mm in (0, 8):
        kareler, son = [], [-1.0]

        def kare(tw, kareler=kareler, son=son, mm=mm):
            if tw.t - son[0] < 0.25 or tw.t < 5.5:
                return
            son[0] = tw.t
            kareler.append(etiket(tw.camera(depth=False, camera="yakin")[0],
                                  f"kamera kalibrasyon hatası {mm} mm", son_olay(tw)))
        ayar = (lambda tw, mm=mm: perturb_camera(tw, mm / 1000, 0, 0, 0, 0, 0)) if mm else None
        kosu.bolum(seed=0, sure=20.0, kare_cb=kare, ikiz_ayar=ayar)
        sutun[mm] = kareler
    n = min(len(v) for v in sutun.values())
    gif_kaydet([np.hstack([sutun[0][i], sutun[8][i]]) for i in range(n)], BURASI / "deney_kalibrasyon.gif", en=760, ms=250)


def panel():
    """Elle kontrol panelini açar, bir küpü elle alıp kutuya bırakan komut dizisini oynatır, ekrandan kaydeder."""
    import time

    from PIL import ImageGrab

    import elle_kontrol as E
    P = E.Panel(pencere=False)
    P.kok.attributes("-topmost", True)
    tw = P.tw
    kayit, son = [], [0.0]
    adimlar = [
        (0.5, lambda: P.kup_ekle("red")), (1.0, lambda: P.bant_hiz.set(60)),
        ("bant", lambda: P.bant_hiz.set(0)), (1.0, P.kupe_git),
        (0.6, lambda: P.adim.set(5)), *[(0.4, lambda: P.ote(0, 0, -1))] * 3,
        (0.4, lambda: P.adim.set(1)), *[(0.3, lambda: P.ote(0, 0, -1))] * 4,
        (0.6, P.vakum), (0.6, lambda: P.adim.set(25)), *[(0.4, lambda: P.ote(0, 0, 1))] * 2,
        (0.4, lambda: P.git_mm(np.array([*P.hucre.info.bins["red"], P.hucre.info.bin_drop_z]) * 1000, dogrusal=False)),
        (0.5, P.vakum), (1.5, lambda: P.git_mm(E.EV_MM, False)), (2.0, None)]
    durum = {"i": 0, "t": time.time()}

    def bant_hazir():
        k = E.detect_cubes(P.hucre.frame(), P.hucre.info)
        return any(c["along"] >= -0.11 for c in k) or time.time() - durum["t"] > 15

    def oynat():
        i = durum["i"]
        if i >= len(adimlar):
            P.kok.destroy()
            return
        bekle, is_ = adimlar[i]
        hazir = not tw.busy and (bant_hazir() if bekle == "bant" else time.time() - durum["t"] >= bekle)
        if hazir:
            if is_ is not None:
                is_()
            durum["i"], durum["t"] = i + 1, time.time()
        P.kok.after(50, oynat)

    def cek():
        if not P.kok.winfo_exists():
            return
        if time.time() - son[0] >= 0.33:
            son[0] = time.time()
            P.kok.update_idletasks()
            x, y = P.kok.winfo_rootx(), P.kok.winfo_rooty()
            ekran = np.asarray(ImageGrab.grab(bbox=(x, y, x + P.kok.winfo_width(), y + P.kok.winfo_height())).convert("RGB"))
            uc = etiket(tw.camera(depth=False, camera="yakin")[0], "3B görünüm (MuJoCo)", son_olay(tw))
            h = ekran.shape[0]
            uc = np.asarray(Image.fromarray(uc).resize((int(uc.shape[1] * h / uc.shape[0]), h)))
            kayit.append(np.hstack([uc, ekran]))
        P.kok.after(40, cek)

    P.kok.after(800, oynat)
    P.kok.after(800, cek)
    P.calis()
    print("olaylar:", [(round(e.t, 1), e.kind) for e in tw.events])
    gif_kaydet(kayit, BURASI / "elle_kontrol.gif", en=1000, ms=330)


def main():
    secim = sys.argv[1:] or ["bolum", "kamera", "deney"]
    if "panel" in secim:
        subprocess.run([sys.executable, __file__, "_panel"], check=True)   # ayrı süreç: panel GLFW, diğerleri EGL
    if "_panel" in secim:
        import os
        os.environ["MUJOCO_GL"] = "glfw"
        panel()
        return
    if {"bolum", "kamera"} & set(secim):
        bolum_ve_kamera(secim)
    if "deney" in secim:
        deney()


if __name__ == "__main__":
    main()
