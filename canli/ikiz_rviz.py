#!/usr/bin/env python3
"""Canlı ikiz (06.11): RViz'de bant + kameranın gördüğü küpler. Kola komut göndermez, yalnız dinler.

  python3 ikiz_rviz.py            # /canli_ikiz/isaretler (visualization_msgs/MarkerArray), çerçeve magician_base_link

Çerçeve: magician_base_link = Dobot kartezyen çerçevesi (dobot_pose_raw ile TF birebir; 06.11 doğrulandı).
Kamera: T_0611_temas2.json (06.11 temas kalibrasyonu, z dahil). Siyah bant derinliği D435'te ~5 mm sapık olduğu için
karede z düzeltmesi YOK; küp üst yüz düzlemi temaslardan (UST: z = a + b x + c y, bant uzak uca ~4 mm alçalıyor).
Küp: bant bölgesindeki doygun renk lekesi -> parlak yarı = üst yüz -> ışınlar küp üst yüz düzlemiyle kesişir ->
merkez + açı (en küçük alanlı dikdörtgen). Aynı renkte bitişik küpler üst yüz uzunluğuna göre bölünür.
Görülmeyen küp KAYIP_S sonra silinir: bant boşsa ikiz de boş.
"""
import os
os.environ.setdefault("OPENBLAS_NUM_THREADS", "1")
os.environ.setdefault("OMP_NUM_THREADS", "1")
import json
import math
import threading
import time
from pathlib import Path

import numpy as np
from scipy import ndimage

try:                                          # ROS olmadan da içe aktarılabilsin (laptopta kayıtlı karelerle sınama)
    import rclpy
    from rclpy.node import Node
    from sensor_msgs.msg import CameraInfo, Image
    from std_msgs.msg import Float64MultiArray
    from visualization_msgs.msg import Marker, MarkerArray
except ImportError:
    rclpy, Node = None, object

C = "/camera/camera"
CERCEVE = "magician_base_link"
T_DOSYA = Path(__file__).resolve().parent / "T_0611_temas2.json"
BANT_Z, KUP = -77.4, 25.0                    # mm; bant üstü (06.11 temas ortalaması), küp kenarı
UST = (-52.2, -0.0054, -0.0113)              # küp üst yüzü z = a + b x + c y (06.11, 8 temas, artık 0,7 mm)
P0, EKSEN = np.array([232.8, 28.7]), np.array([0.4413, 0.8973])   # 06.11: eski bant çizgisi görüntüden yeni T ye aktarıldı
YAN = np.array([EKSEN[1], -EKSEN[0]])
GENISLIK = 108.0                             # bant kenarı ölçümü (kit ön kontrolü)
S_BAS, S_GORUS, S_SON = -370.0, 185.0, 330.0  # baş ucu (görüntüde), görüş alanının sonu, uzak uç (kit boyu varsayımı)
KAYIP_S, HZ = 1.5, 2.0
ORTU_MM, ORTU_Z, ORTU_S, TUT_S = 40.0, 30.0, 20.0, 120.0   # vantuz altı bölge, örtülü/tutulan küp ömrü
DZ0 = 0.0                                    # 06.11 T z dahil
RENK = {"kırmızı": (0.85, 0.1, 0.1), "sarı": (0.95, 0.85, 0.1), "yeşil": (0.1, 0.75, 0.25), "mavi": (0.1, 0.4, 0.95)}


def hsv(rgb):
    r, g, b = [rgb[..., i].astype(float) / 255 for i in range(3)]
    mx, mn = np.maximum(np.maximum(r, g), b), np.minimum(np.minimum(r, g), b)
    d = np.where(mx - mn == 0, 1e-9, mx - mn)
    h = np.where(mx == r, (g - b) / d % 6, np.where(mx == g, (b - r) / d + 2, (r - g) / d + 4)) * 60
    return h, (mx - mn) / np.maximum(mx, 1e-9), mx


def renk_maskeleri(rgb):
    h, s, v = hsv(rgb)
    # 06.11 D435 ölçümü: sarı h~80 s~0.43 (soluk), yeşil h~166 s 1, mavi h~205 s 1, bant rayı h~193 s~0.5 (mavi sanılıyordu)
    return {"sarı": (h >= 45) & (h < 100) & (s > 0.30) & (v > 0.6),
            "yeşil": (h >= 120) & (h < 185) & (s > 0.6) & (v > 0.3),
            "mavi": (h >= 195) & (h < 250) & (s > 0.75) & (v > 0.3),
            "kırmızı": ((h < 15) | (h >= 345)) & (s > 0.5) & (v > 0.3)}   # pembe işaret (h 285-340) dışarıda


def bant_poligonu(Ti, K, z, s0, s1, pay):
    kose = [P0 + s * EKSEN + y * YAN for s, y in ((s0, -GENISLIK / 2 - pay), (s0, GENISLIK / 2 + pay),
                                                  (s1, GENISLIK / 2 + pay), (s1, -GENISLIK / 2 - pay))]
    uv = []
    for q in kose:
        c = Ti[:3, :3] @ (np.array([q[0], q[1], z]) / 1000) + Ti[:3, 3]
        uv.append((K @ (c / c[2]))[:2])
    return np.array(uv)


def poligon_ici(uv, w, h):
    v, u = np.mgrid[0:h, 0:w]
    ic = np.ones((h, w), bool)
    n = len(uv)
    isaret = None
    for i in range(n):
        a, b = uv[i], uv[(i + 1) % n]
        cr = (b[0] - a[0]) * (v - a[1]) - (b[1] - a[1]) * (u - a[0])
        isaret = np.sign(cr.sum()) if isaret is None else isaret
        ic &= cr * isaret >= 0
    return ic


def en_kucuk_dikdortgen_acisi(Q):
    best = min((np.ptp(Q @ [math.cos(t), math.sin(t)]) * np.ptp(Q @ [-math.sin(t), math.cos(t)]), t)
               for t in np.radians(np.arange(0, 90, 1.0)))
    return best[1]


def ust_z(x, y):
    return UST[0] + UST[1] * x + UST[2] * y


def kupleri_bul(rgb, dep, K, T):
    """-> ([{renk, x, y, z, aci}], dz). Koordinatlar taban mm, z = küp merkezi."""
    # yalnız bandı kapsayan kırpıntı işlenir (Xavier'de tam kare ~%200 CPU yiyordu)
    Tn0 = T.copy()
    Tn0[2, 3] += DZ0 / 1000
    uv = np.vstack([bant_poligonu(np.linalg.inv(Tn0), K, z_, S_BAS, S_GORUS, 25) for z_ in (BANT_Z, BANT_Z + KUP + 10)])
    u0, v0 = max(0, int(uv[:, 0].min())), max(0, int(uv[:, 1].min()))
    u1, v1 = min(dep.shape[1], int(uv[:, 0].max()) + 1), min(dep.shape[0], int(uv[:, 1].max()) + 1)
    rgb, dep = rgb[v0:v1, u0:u1], dep[v0:v1, u0:u1]
    K = K.copy()
    K[0, 2] -= u0
    K[1, 2] -= v0
    h, w = dep.shape
    v, u = np.mgrid[0:h, 0:w]
    mx = rgb.max(2)
    # kamera canlı mı: bant içinde geçerli derinlik (z düzeltmesi artık yok, 06.11 temas kalibrasyonu)
    bant0 = poligon_ici(bant_poligonu(np.linalg.inv(T), K, BANT_Z, -300, 150, -8), w, h)
    if ((dep > 0) & bant0).sum() < 500:
        return [], None
    dz = 0.0
    Tz = T.copy()
    Ti = np.linalg.inv(Tz)
    bant = poligon_ici(bant_poligonu(Ti, K, BANT_Z + KUP, S_BAS + 25, S_GORUS, 0), w, h)
    out = []
    for ad, m in renk_maskeleri(rgb).items():
        m = ndimage.binary_opening(m & bant, iterations=2)
        lab, n = ndimage.label(m)
        for k in range(1, n + 1):
            mk = lab == k
            if mk.sum() < 120:
                continue
            ust = ndimage.binary_opening(mk & (mx >= np.percentile(mx[mk], 55)), iterations=1)
            if ust.sum() < 40:
                continue
            ray = np.stack([(u[ust] - K[0, 2]) / K[0, 0], (v[ust] - K[1, 2]) / K[1, 1], np.ones(ust.sum())], -1) @ Tz[:3, :3].T
            a_, b_, c_ = UST[0] / 1000, UST[1], UST[2]      # ışın ∩ eğik üst yüz düzlemi
            s = (a_ + b_ * Tz[0, 3] + c_ * Tz[1, 3] - Tz[2, 3]) / (ray[:, 2] - b_ * ray[:, 0] - c_ * ray[:, 1])
            Q = (Tz[:2, 3] + s[:, None] * ray[:, :2]) * 1000
            # bitişik aynı renk küpler: üst yüz ana eksen boyunca 25 mm'lik parçalara böl
            c0 = Q.mean(0)
            ev, evec = np.linalg.eigh(np.cov((Q - c0).T))
            ana = evec[:, -1]
            t = (Q - c0) @ ana
            L = np.percentile(t, 98) - np.percentile(t, 2)
            G = np.percentile((Q - c0) @ evec[:, 0], 98) - np.percentile((Q - c0) @ evec[:, 0], 2)
            if G < 9:                               # ince uzun leke (ray parlaması); 14 mm kısmen örtülü sarıyı eliyordu
                continue
            # tek kare küpün ana ekseni köşegene oturabilir (L ≤ 35); bitişik iki küp L ≈ 50 (06.11 düzeltme)
            parca = max(1, int(round((L + 3) / KUP))) if L > 40 else 1
            sinir = np.linspace(t.min(), t.max() + 1e-6, parca + 1)
            for i in range(parca):
                sec = (t >= sinir[i]) & (t < sinir[i + 1])
                if sec.sum() < 20:
                    continue
                q = Q[sec]
                c = q.mean(0)
                if parca > 1:                       # parçanın merkezi: dilim ortası, yanal ortalama
                    c = c0 + ana * (sinir[i] + sinir[i + 1]) / 2 + ((q - c0) - ((q - c0) @ ana)[:, None] * ana).mean(0)
                aci = en_kucuk_dikdortgen_acisi(Q - c0)
                qb = c - P0
                if abs(qb @ YAN) > GENISLIK / 2 - 8 or not S_BAS + 25 < qb @ EKSEN < S_GORUS:
                    continue
                out.append({"renk": ad, "x": float(c[0]), "y": float(c[1]), "z": ust_z(c[0], c[1]) - KUP / 2, "aci": float(aci),
                            "px": int(sec.sum())})
    return out, dz


def kuat(yaw):
    return 0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2)


class Ikiz(Node):
    def __init__(self):
        super().__init__("canli_ikiz")
        self.T = np.array(json.load(open(T_DOSYA))["T_base_cam"])
        self.rgb, self.d, self.K = None, None, None
        self.create_subscription(Image, f"{C}/color/image_raw", lambda m: setattr(self, "rgb", m), 2)
        self.create_subscription(Image, f"{C}/aligned_depth_to_color/image_raw", lambda m: setattr(self, "d", m), 2)
        self.create_subscription(CameraInfo, f"{C}/color/camera_info",
                                 lambda m: setattr(self, "K", np.array(m.k).reshape(3, 3)), 2)
        self.pub = self.create_publisher(MarkerArray, "/canli_ikiz/isaretler", 2)
        import sys as _s
        _s.path.insert(0, str(Path(__file__).resolve().parent))        # konteynerde /canli/dobot_twin
        _s.path.insert(0, str(Path(__file__).resolve().parents[1]))    # depoda ../dobot_twin
        from dobot_twin import kinematics as KIN
        from dobot_twin.params import TwinParams
        self.KIN, self.kol, self.vantuz = KIN, TwinParams.fablab().arm, None
        self.create_subscription(Float64MultiArray, "dobot_pose_raw", self._poz, 10)
        self.izler = []                       # [{renk, x, y, z, aci, son}]
        self.kilit = threading.Lock()
        self.create_timer(1.0 / HZ, self.adim)
        self.get_logger().info("canlı ikiz: /canli_ikiz/isaretler")

    def _poz(self, m):
        x, y, z, r = m.data[:4]
        self.vantuz = np.asarray(self.KIN.reported_to_cup((x * 1000, y * 1000, z * 1000, r), self.kol)) * 1000

    def kare(self):
        m, d = self.rgb, self.d
        if m is None or d is None or self.K is None:
            return None
        rgb = np.frombuffer(bytes(m.data), np.uint8).reshape(m.height, m.width, -1)[..., :3]
        if m.encoding.lower().startswith("bgr"):
            rgb = rgb[..., ::-1]
        dep = np.frombuffer(bytes(d.data), np.uint16).reshape(d.height, d.width)
        return np.ascontiguousarray(rgb), dep

    def adim(self):
        if not self.kilit.acquire(blocking=False):
            return
        try:
            k = self.kare()
            simdi = time.time()
            dz = None
            if k is not None:
                gor, dz = kupleri_bul(*k, self.K, self.T)
                self.izle(gor, simdi)
            self.yayinla(simdi, dz)
        finally:
            self.kilit.release()

    def izle(self, gor, simdi):
        """Durumlar: gorulen (kamerada), ortulu (alçak vantuzun altında, görülmüyor), tutuluyor (vantuz kalktı,
        eski yerinde yok -> vantuza bağlı). Vantuz alçakken altındaki tespitler (kol / tutulan küp) yok sayılır."""
        v = self.vantuz
        alcak = v is not None and v[2] < ORTU_Z
        yakin = lambda o: v is not None and math.hypot(o["x"] - v[0], o["y"] - v[1]) < ORTU_MM
        if alcak:
            gor = [g for g in gor if not yakin(g)]
        eslesen = []
        for g in gor:                                      # en yakın aynı renk iz (20 mm) güncellenir
            ad = [i for i in self.izler if i["renk"] == g["renk"] and i["durum"] != "tutuluyor" and i not in eslesen
                  and math.hypot(i["x"] - g["x"], i["y"] - g["y"]) < 20]
            if ad:
                i = min(ad, key=lambda i: math.hypot(i["x"] - g["x"], i["y"] - g["y"]))
                i.update(x=0.5 * i["x"] + 0.5 * g["x"], y=0.5 * i["y"] + 0.5 * g["y"], aci=g["aci"], son=simdi,
                         durum="gorulen")
            else:
                tut = [i for i in self.izler if i["durum"] == "tutuluyor" and i["renk"] == g["renk"]]
                if tut:          # aynı renkte yeni küp göründü: vantuzdaki bırakıldı (bırakırken vantuz altı yok sayılıyor)
                    i = tut[0]
                    i.update(x=g["x"], y=g["y"], z=g["z"], aci=g["aci"], son=simdi, durum="gorulen")
                else:
                    i = {**g, "son": simdi, "durum": "gorulen"}
                    self.izler.append(i)
            eslesen.append(i)
        kalan = []
        for i in self.izler:
            if i in eslesen:
                kalan.append(i)
            elif i["durum"] == "tutuluyor":
                if v is not None and simdi - i["son"] < TUT_S:
                    i.update(x=float(v[0]), y=float(v[1]), z=float(v[2]) - KUP / 2)
                    kalan.append(i)
            elif alcak and yakin(i):
                i["durum"] = "ortulu"
                i["ortu_son"] = simdi
                kalan.append(i)
            elif i["durum"] == "ortulu" and simdi - i.get("ortu_son", 0) < ORTU_S:
                # vantuz uzaklaştı, küp eski yerinde görünmüyor: alındı say
                if v is not None and not yakin(i) and not any(t["durum"] == "tutuluyor" for t in self.izler):
                    i.update(durum="tutuluyor", x=float(v[0]), y=float(v[1]), z=float(v[2]) - KUP / 2, son=simdi)
                kalan.append(i)
            elif simdi - i["son"] < KAYIP_S:
                kalan.append(i)
        self.izler = kalan

    def mk(self, ns, i, tip, ar):
        m = Marker()
        m.header.frame_id = CERCEVE
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns, m.id, m.type, m.action = ns, i, tip, Marker.ADD
        ar.markers.append(m)
        return m

    def yayinla(self, simdi, dz):
        ar = MarkerArray()
        sil = Marker()
        sil.header.frame_id, sil.action = CERCEVE, Marker.DELETEALL
        ar.markers.append(sil)
        yaw = math.atan2(EKSEN[1], EKSEN[0])
        # bant: görüş alanı içindeki kısım koyu, dışı açık; iki kenar rayı
        for i, (s0, s1, renk) in enumerate(((S_BAS, S_GORUS, (0.12, 0.12, 0.13, 1.0)),
                                            (S_GORUS, S_SON, (0.35, 0.35, 0.38, 0.6)))):
            m = self.mk("bant", i, Marker.CUBE, ar)
            c = P0 + (s0 + s1) / 2 * EKSEN
            m.pose.position.x, m.pose.position.y, m.pose.position.z = c[0] / 1000, c[1] / 1000, (BANT_Z - 10) / 1000
            m.pose.orientation.z, m.pose.orientation.w = kuat(yaw)[2:]
            m.scale.x, m.scale.y, m.scale.z = (s1 - s0) / 1000, GENISLIK / 1000, 0.020
            m.color.r, m.color.g, m.color.b, m.color.a = renk
        for j, y in enumerate((-GENISLIK / 2 - 6, GENISLIK / 2 + 6)):
            m = self.mk("bant", 10 + j, Marker.CUBE, ar)
            c = P0 + (S_BAS + S_SON) / 2 * EKSEN + y * YAN
            m.pose.position.x, m.pose.position.y, m.pose.position.z = c[0] / 1000, c[1] / 1000, (BANT_Z - 5) / 1000
            m.pose.orientation.z, m.pose.orientation.w = kuat(yaw)[2:]
            m.scale.x, m.scale.y, m.scale.z = (S_SON - S_BAS) / 1000, 0.008, 0.030
            m.color.r, m.color.g, m.color.b, m.color.a = 0.75, 0.75, 0.78, 1.0
        # küpler
        for n, i in enumerate(self.izler):
            m = self.mk("kup", n, Marker.CUBE, ar)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = i["x"] / 1000, i["y"] / 1000, i["z"] / 1000
            m.pose.orientation.z, m.pose.orientation.w = kuat(i["aci"])[2:]
            m.scale.x = m.scale.y = m.scale.z = KUP / 1000
            r, g, b = RENK[i["renk"]]
            yas = simdi - i["son"]
            a = {"gorulen": 1.0 if yas < 0.6 else 0.45, "ortulu": 0.35, "tutuluyor": 0.9}[i["durum"]]
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, a
        if self.vantuz is not None:                  # gerçek vantuz ucu (URDF'de gripper çiziliyor)
            m = self.mk("vantuz", 0, Marker.CYLINDER, ar)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = [float(c) / 1000 for c in
                                                                        (self.vantuz[0], self.vantuz[1], self.vantuz[2] + 5)]
            m.pose.orientation.w = 1.0
            m.scale.x, m.scale.y, m.scale.z = 0.016, 0.016, 0.010
            m.color.r, m.color.g, m.color.b, m.color.a = 0.85, 0.85, 0.9, 0.9
        t = self.mk("bilgi", 0, Marker.TEXT_VIEW_FACING, ar)
        c = P0 + S_GORUS * EKSEN + (GENISLIK / 2 + 40) * YAN          # bandın uzak ucunun yanında, yukarıda
        t.pose.position.x, t.pose.position.y, t.pose.position.z = c[0] / 1000, c[1] / 1000, 0.0
        t.scale.z = 0.02
        t.color.r = t.color.g = t.color.b = t.color.a = 1.0
        sayi = {}
        for i in [i for i in self.izler if i["durum"] != "tutuluyor"]:
            sayi[i["renk"]] = sayi.get(i["renk"], 0) + 1
        tut = [i["renk"] for i in self.izler if i["durum"] == "tutuluyor"]
        t.text = (f"bantta {sum(sayi.values())} küp " + " ".join(f"{k}:{v}" for k, v in sayi.items())
                  if sayi else "bant boş") + (f" | vantuzda: {tut[0]}" if tut else "") + ("" if dz is not None else " (kamera yok)")
        t.text = t.text.translate(str.maketrans("çğıöşüÇĞİÖŞÜ", "cgiosuCGIOSU"))   # RViz yazı tipi Türkçe harf basmıyor
        self.pub.publish(ar)


def main():
    rclpy.init()
    n = Ikiz()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
