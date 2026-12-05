#!/usr/bin/env python3
"""Elle kontrol: kolu düğmelerle sür, vakumu aç/kapat, bandı çalıştır, küp ekle; sensörlerin ne gördüğünü canlı izle.

  python3 ornekler/elle_kontrol.py

İki pencere açılır:
  * MuJoCo 3B görünümü (fareyle döndür/yakınlaştır; çift tıkla + Ctrl+sağ sürükle ile bir küpü it)
  * Kumanda paneli: kol / vakum / bant / küp düğmeleri ve SENSÖR verileri (denetleyicinin gördüğü her şey)

Klavye (kumanda paneli seçiliyken):
  ← → : y −/+     ↑ ↓ : x +/−     PgUp / PgDn : z +/−     Q / E : vantuz açısı r −/+
  Boşluk : vakum aç/kapa     B : bant ileri/dur     H : eve dön     1-4 : kırmızı/yeşil/mavi/sarı küp ekle

Koordinatlar kol tabanı çerçevesinde (magician_base_link), mm: x ileri, y sola, z yukarı; z=0 omuz ekseni
yüksekliği, masa z=-131, bant üstü z=-71, küp üstü z=-46.
"""
from __future__ import annotations

import base64
import io
import math
import os
import sys
import time
import tkinter as tk
from pathlib import Path

os.environ["MUJOCO_GL"] = "glfw"   # 3B pencere (GLFW) açılacak: kamera görüntüsü de aynı altyapıyla çizilmeli
sys.path.insert(0, str(Path(__file__).resolve().parent))
import mujoco.viewer  # noqa: E402
import numpy as np  # noqa: E402
from PIL import Image  # noqa: E402

import kosu  # noqa: E402,F401  (depo kökünü yola ekler)
from cell.api import SimCell, camera_extrinsic  # noqa: E402
from cell.controller_baseline import detect_cubes  # noqa: E402
from dobot_twin import kinematics as K  # noqa: E402
from dobot_twin.params import TwinParams  # noqa: E402
from dobot_twin.sim import MOVJ_XYZ, MOVL_XYZ, DobotTwin  # noqa: E402

RENKLER = {"red": "kırmızı", "green": "yeşil", "blue": "mavi", "yellow": "sarı"}
RENK_HEX = {"red": "#d9534f", "green": "#3c9a4a", "blue": "#2a6fdb", "yellow": "#e0c020"}
OLAY_TR = {"grasp": "tuttu", "release": "bıraktı", "delivered": "TESLİM", "wrong_bin": "yanlış kutu",
           "dropped": "düşürdü", "fell_off_belt": "banttan düştü", "crushed": "EZDİ", "knocked": "çarptı",
           "no_seal": "vakum tutmadı", "alarm": "ALARM"}
EV_MM = (200.0, 0.0, 0.0)          # eve dönüş: vantuz ucu, kol tabanı çerçevesi


class Panel:
    def __init__(self, pencere: bool = True):
        self.tw = DobotTwin(TwinParams.fablab())
        self.tw.reset(seed=0)
        self.p = self.tw.p
        self.hucre = SimCell(self.tw, camera_extrinsic(self.tw))   # kamera karesi + hücre bilgisi (denetleyicinin gördüğü)
        self.r = 0.0
        self.mesaj = ""
        self.olay_say = 0
        self.son_kamera = -1.0
        self.v = mujoco.viewer.launch_passive(self.tw.m, self.tw.d) if pencere else None   # None: yalnız panel (kayıt için)
        self.t0 = time.time()

        self.kok = tk.Tk()
        self.kok.title("Dijital ikiz - elle kontrol")
        self.kok.geometry("+20+40")
        self._arayuz()
        self._tuslar()
        self.git_mm(EV_MM, dogrusal=False)
        self.kok.after(10, self.dongu)

    # ------------------------------------------------------------------ arayüz
    def _arayuz(self):
        sol = tk.Frame(self.kok, padx=8, pady=8)
        sol.grid(row=0, column=0, sticky="n")
        sag = tk.Frame(self.kok, padx=8, pady=8)
        sag.grid(row=0, column=1, sticky="n")

        kol = tk.LabelFrame(sol, text="Kol (vantuz ucu)", padx=6, pady=6)
        kol.pack(fill="x")
        tk.Label(kol, text="adım [mm]").grid(row=0, column=0, sticky="w")
        self.adim = tk.IntVar(value=10)
        for i, a in enumerate((1, 5, 10, 25)):
            tk.Radiobutton(kol, text=str(a), variable=self.adim, value=a).grid(row=0, column=1 + i)
        self.dogrusal = tk.BooleanVar(value=True)
        tk.Checkbutton(kol, text="doğrusal (MOVL)", variable=self.dogrusal).grid(row=1, column=0, columnspan=5, sticky="w")
        b = dict(width=6, repeatdelay=300, repeatinterval=120)
        tk.Button(kol, text="x +", command=lambda: self.ote(1, 0, 0), **b).grid(row=2, column=2)
        tk.Button(kol, text="y +", command=lambda: self.ote(0, 1, 0), **b).grid(row=3, column=1)
        tk.Button(kol, text="y −", command=lambda: self.ote(0, -1, 0), **b).grid(row=3, column=3)
        tk.Button(kol, text="x −", command=lambda: self.ote(-1, 0, 0), **b).grid(row=4, column=2)
        tk.Button(kol, text="z ▲", command=lambda: self.ote(0, 0, 1), **b).grid(row=2, column=4)
        tk.Button(kol, text="z ▼", command=lambda: self.ote(0, 0, -1), **b).grid(row=4, column=4)
        tk.Button(kol, text="r ⟲", command=lambda: self.dondur(-1), **b).grid(row=2, column=0)
        tk.Button(kol, text="r ⟳", command=lambda: self.dondur(1), **b).grid(row=4, column=0)
        tk.Button(kol, text="eve dön", command=lambda: self.git_mm(EV_MM, False), width=6).grid(row=3, column=2)
        hd = tk.Frame(kol)
        hd.grid(row=5, column=0, columnspan=5, pady=(6, 0))
        self.giris = []
        for ad in ("x", "y", "z"):
            tk.Label(hd, text=ad).pack(side="left")
            e = tk.Entry(hd, width=6)
            e.pack(side="left")
            self.giris.append(e)
        tk.Button(hd, text="git", command=self.git_giris).pack(side="left", padx=4)
        tk.Button(kol, text="banttaki en yakın küpün üstüne git (kameradan)", command=self.kupe_git).grid(
            row=6, column=0, columnspan=5, pady=(6, 0), sticky="we")

        vak = tk.LabelFrame(sol, text="Vakum", padx=6, pady=6)
        vak.pack(fill="x", pady=(8, 0))
        self.vak_dug = tk.Button(vak, text="vakum AÇ", width=24, command=self.vakum)
        self.vak_dug.pack()

        bant = tk.LabelFrame(sol, text="Konveyör bant [mm/s]", padx=6, pady=6)
        bant.pack(fill="x", pady=(8, 0))
        self.bant_hiz = tk.Scale(bant, from_=-120, to=120, orient="horizontal", length=230, resolution=5,
                                 command=lambda v: self.tw.conveyor(float(v) / 1000))
        self.bant_hiz.pack()
        tk.Button(bant, text="durdur", command=lambda: self.bant_hiz.set(0)).pack()

        kup = tk.LabelFrame(sol, text="Banda küp ekle (bantın başına)", padx=6, pady=6)
        kup.pack(fill="x", pady=(8, 0))
        for renk, ad in RENKLER.items():
            tk.Button(kup, text=ad, bg=RENK_HEX[renk], fg="white", width=6,
                      command=lambda r=renk: self.kup_ekle(r)).pack(side="left", padx=2)
        tk.Button(sol, text="sahneyi sıfırla", command=self.sifirla).pack(pady=(10, 0))

        # ---- sensörler
        sen = tk.LabelFrame(sag, text="SENSÖRLER: denetleyicinin gördüğü her şey", padx=6, pady=6)
        sen.pack(fill="x")
        self.sen_yazi = tk.Label(sen, justify="left", font=("Courier", 10), anchor="w")
        self.sen_yazi.pack(fill="x")
        kam = tk.Frame(sen)
        kam.pack(pady=(6, 0))
        self.rgb_lbl = tk.Label(kam)
        self.rgb_lbl.grid(row=0, column=0)
        self.der_lbl = tk.Label(kam)
        self.der_lbl.grid(row=0, column=1)
        tk.Label(kam, text="D435 renk (30 Hz)").grid(row=1, column=0)
        tk.Label(kam, text="D435 hizalı derinlik (beyaz = veri yok)").grid(row=1, column=1)
        self.algi_yazi = tk.Label(sen, justify="left", font=("Courier", 10), anchor="w")
        self.algi_yazi.pack(fill="x", pady=(6, 0))

        gt = tk.LabelFrame(sag, text="YER GERÇEĞİ (yalnız simülasyonda; denetleyici bunu GÖREMEZ)", padx=6, pady=6)
        gt.pack(fill="x", pady=(8, 0))
        self.gt_yazi = tk.Label(gt, justify="left", font=("Courier", 10), anchor="w")
        self.gt_yazi.pack(fill="x")

        self.durum = tk.Label(self.kok, anchor="w", fg="#a03030", padx=8)
        self.durum.grid(row=1, column=0, columnspan=2, sticky="we")

    def _tuslar(self):
        k = self.kok
        k.bind("<Up>", lambda e: self.ote(1, 0, 0))
        k.bind("<Down>", lambda e: self.ote(-1, 0, 0))
        k.bind("<Left>", lambda e: self.ote(0, 1, 0))
        k.bind("<Right>", lambda e: self.ote(0, -1, 0))
        k.bind("<Prior>", lambda e: self.ote(0, 0, 1))
        k.bind("<Next>", lambda e: self.ote(0, 0, -1))
        k.bind("<q>", lambda e: self.dondur(-1))
        k.bind("<e>", lambda e: self.dondur(1))
        k.bind("<space>", lambda e: self.vakum())
        k.bind("<b>", lambda e: self.bant_hiz.set(0 if abs(self.bant_hiz.get()) > 0 else 60))
        k.bind("<h>", lambda e: self.git_mm(EV_MM, False))
        for i, r in enumerate(RENKLER, start=1):
            k.bind(str(i), lambda e, r=r: self.kup_ekle(r))

    # ------------------------------------------------------------------ komutlar
    def vantuz_mm(self):
        return np.array(K.reported_to_cup(self.tw.pose(), self.p.arm)) * 1000

    def git_mm(self, xyz_mm, dogrusal=None):
        """Vantuz ucunu xyz_mm'ye götür. Kol meşgulse komut atlanır (basılı tutulan düğme tekrar dener)."""
        if self.tw.busy:
            return False
        dogrusal = self.dogrusal.get() if dogrusal is None else dogrusal
        hedef = K.cup_to_reported(tuple(np.asarray(xyz_mm) / 1000), self.r, self.p.arm)
        ok, neden = self.tw.ptp(MOVL_XYZ if dogrusal else MOVJ_XYZ, hedef, 0.6, 0.6)
        self.mesaj = "" if ok else f"komut reddedildi: {neden}  (hedef {np.round(xyz_mm, 1).tolist()} mm)"
        return ok

    def ote(self, dx, dy, dz):
        a = self.adim.get()
        self.git_mm(self.vantuz_mm() + np.array([dx, dy, dz]) * a)

    def dondur(self, yon):
        eski = self.r
        self.r = max(-140.0, min(140.0, self.r + 15 * yon))
        if not self.git_mm(self.vantuz_mm()):
            self.r = eski

    def git_giris(self):
        try:
            xyz = [float(e.get().replace(",", ".")) for e in self.giris]
        except ValueError:
            self.mesaj = "x, y, z sayı olmalı (mm)"
            return
        self.git_mm(xyz)

    def kupe_git(self):
        kupler = detect_cubes(self.hucre.frame(), self.hucre.info)
        if not kupler:
            self.mesaj = "kamera bantta küp görmüyor"
            return
        v = self.vantuz_mm()
        k = min(kupler, key=lambda c: np.linalg.norm(c["xyz"][:2] * 1000 - v[:2]))
        hedef = np.array(k["xyz"]) * 1000 + np.array([0, 0, 20.0])          # küp tepesinin 20 mm üstü
        if self.git_mm(hedef, dogrusal=False):
            self.mesaj = f"{RENKLER[k['color']]} küpün üstüne gidiyor; z ▼ ile in, vakumu aç"

    def vakum(self):
        self.tw.suction(not self.tw.suction_on)

    def kup_ekle(self, renk):
        i = self.tw.spawn(renk, lateral=float(self.tw.rng.uniform(-0.01, 0.01)),
                          yaw=float(self.tw.rng.uniform(-math.pi, math.pi)))
        self.mesaj = "" if i >= 0 else f"en çok {self.p.parts.max_parts} küp: sıfırla"

    def sifirla(self):
        self.tw.reset(seed=int(time.time()) % 1000)
        self.bant_hiz.set(0)
        self.r = 0.0
        self.olay_say = 0
        self.t0 = time.time()
        self.git_mm(EV_MM, False)

    # ------------------------------------------------------------------ döngü
    def dongu(self):
        if self.v is not None and not self.v.is_running():
            self.kok.destroy()
            return
        hedef = time.time() - self.t0                      # simülasyonu gerçek zamana kilitle
        sinir = self.tw.t + 0.1
        while self.tw.t < min(hedef, sinir):
            self.tw.step(0.01)
        if hedef - self.tw.t > 0.5:                        # bilgisayar yetişemiyorsa geride kalma
            self.t0 = time.time() - self.tw.t
        if self.v is not None:
            self.v.sync()
        if self.tw.t - self.son_kamera >= 0.25:            # panel 4 Hz (kamera 30 Hz üretir, panel yavaş gösterir)
            self.son_kamera = self.tw.t
            self.goster()
        self.kok.after(15, self.dongu)

    @staticmethod
    def _foto(dizi, en=320):
        im = Image.fromarray(dizi)
        im = im.resize((en, int(im.height * en / im.width)))
        b = io.BytesIO()
        im.save(b, "PNG")
        return tk.PhotoImage(data=base64.b64encode(b.getvalue()))

    def goster(self):
        tw = self.tw
        j = tw.joints
        poz = tw.pose()
        v = self.vantuz_mm()
        durum = "ALARM: " + tw.alarm if tw.alarm else ("hareket ediyor" if tw.busy else "boşta")
        olaylar = [f"{e.t:6.1f} s  {OLAY_TR.get(e.kind, e.kind):14s} {e.info}" for e in tw.events[-5:]]
        self.sen_yazi.config(text="\n".join([
            f"zaman              {tw.t:7.2f} s",
            f"eklemler J1..J4    {j[0]:7.1f} {j[1]:7.1f} {j[2]:7.1f} {j[3]:7.1f} °   (step motor, sürücü raporu)",
            f"raporlanan poz     x {poz[0]:6.1f}  y {poz[1]:6.1f}  z {poz[2]:6.1f} mm  r {poz[3]:6.1f}°  (bilek noktası)",
            f"vantuz ucu         x {v[0]:6.1f}  y {v[1]:6.1f}  z {v[2]:6.1f} mm  (bilekten hesaplanır)",
            f"kol durumu         {durum}",
            f"vakum              {'AÇIK' if tw.suction_on else 'kapalı'}   (komut; basınç sensörü YOK)",
            f"bant               komut {1000 * tw.belt_cmd:6.0f}  gerçek {1000 * tw.belt_speed:6.0f} mm/s",
            "son olaylar (değerlendirme günlüğü):", *(olaylar or ["   -"])]))
        self.vak_dug.config(text="vakum KAPAT" if tw.suction_on else "vakum AÇ",
                            bg="#7cc47c" if tw.suction_on else self.kok.cget("bg"))
        fr = self.hucre.frame()
        self._rgb = self._foto(fr.rgb)
        d = fr.depth_mm.astype(float)
        gecerli = d > 0
        if gecerli.any():
            lo, hi = np.percentile(d[gecerli], [2, 98])
            g = np.clip((d - lo) / max(1.0, hi - lo), 0, 1)
            renkli = (np.stack([g, 1 - np.abs(g - 0.5) * 2, 1 - g], -1) * 220).astype(np.uint8)
            renkli[~gecerli] = 255
        else:
            renkli = np.full(d.shape + (3,), 255, np.uint8)
        self._der = self._foto(renkli)
        self.rgb_lbl.config(image=self._rgb)
        self.der_lbl.config(image=self._der)
        kupler = detect_cubes(fr, self.hucre.info)
        self.algi_yazi.config(text="kameradan algılanan küpler (derinlik + renk -> 3B):\n" + (
            "\n".join(f"   {RENKLER[c['color']]:8s} x {1000 * c['xyz'][0]:6.1f}  y {1000 * c['xyz'][1]:6.1f}  "
                      f"z {1000 * c['xyz'][2]:6.1f} mm  ({c['pixels']} piksel)" for c in kupler) or "   - (bantta görünür küp yok)"))
        bh = self.p.arm.base_height
        gt = [f"   #{s['id']} {RENKLER[s['color']]:8s} x {1000 * s['pos'][0]:6.1f}  y {1000 * s['pos'][1]:6.1f}  "
              f"z {1000 * (s['pos'][2] - bh):6.1f} mm (merkez){'  <- vantuzda' if s['held'] else ''}"
              for s in tw.part_states()]
        self.gt_yazi.config(text="\n".join(gt) if gt else "   - (sahnede küp yok: soldan ekle)")
        self.durum.config(text=self.mesaj)

    def calis(self):
        try:
            self.kok.mainloop()
        finally:
            if self.v is not None:
                self.v.close()
            self.tw.close()


if __name__ == "__main__":
    Panel().calis()
