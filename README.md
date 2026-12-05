# Dijital İkiz Örneği: Dobot Magician + Konveyör + Derinlik Kamerası

Gerçek bir robot hücresinin çalışan dijital ikizi: **MuJoCo** fizik motorunda bir Dobot Magician kol, konveyör bant,
Intel RealSense D435 derinlik kamerası ve renkli küpler. Kol, kameradan küpleri bulup bant üzerinden alıyor ve
rengine göre kutulara bırakıyor. Aynı denetleyici kodu hem ikizde hem gerçek hücrede (ROS 2) çalışıyor.

![ikiz çalışırken](belgeler/bolum.gif)

![sahne ve kamera görüntüsü](belgeler/ilk_bakis.png)

Bu depo iki amaca hizmet ediyor:

1. **Çalışan bir örnek:** kurup çalıştırabilir, kolu izleyebilir, kodu değiştirebilirsiniz.
2. **Kendi ikizinizi kurmak için şablon:** [`IKIZ_REHBERI.md`](IKIZ_REHBERI.md) yapay zeka asistanınızın
   (Claude, ChatGPT, Copilot, Cursor…) okuyacağı biçimde yazıldı. Bu ikizin nasıl kurulduğunu, hangi parçanın
   neden öyle olduğunu ve başka bir sisteme (uçak, drone, araç, üretim hattı…) nasıl uyarlanacağını anlatır.

## Hızlı başlangıç

```bash
git clone https://github.com/printbora/dobot-dijital-ikiz && cd dobot-dijital-ikiz
python3 -m venv .venv && source .venv/bin/activate        # Windows: .venv\Scripts\activate
pip install -r requirements.txt

python3 ornekler/ilk_bakis.py          # sahneyi kur, kamera görüntüsü + derinlik kaydet  -> cikti/
python3 ornekler/bolum_video.py        # hazır denetleyiciyle bir bölüm koş, GIF kaydet     -> cikti/bolum.gif
python3 ornekler/izle.py               # MuJoCo penceresinde canlı izle (ekran gerekir)
python3 -m pytest -q tests/            # ikizin testleri
```

ROS yüklü (`source /opt/ros/...`) bir terminalde pytest, ROS'un eklentileri yüzünden `No module named 'yaml'` gibi
hatalar verebilir: `env -u PYTHONPATH python3 -m pytest -q tests/` ile çalıştırın.

Ekransız bir makinede (sunucu, WSL) görüntü için `MUJOCO_GL=egl` (NVIDIA/Intel GPU) ya da `MUJOCO_GL=osmesa`
kullanılır; örnekler `egl`'yi varsayar. Windows ve macOS'te `MUJOCO_GL` ayarlamayın (`set MUJOCO_GL=` ile boşaltın).

## Deney ortamı: "Şunu değiştirirsem ne olur?"

```bash
python3 ornekler/deney.py --ayar conveyor.tilt_deg --degerler 0 3 6 10          # bant eğimi
python3 ornekler/deney.py --ayar kalibrasyon.kamera_x_mm --degerler 0 4 8 12   # kamera kalibrasyon hatası
python3 ornekler/deney.py --ayar denetleyici.BELT_SPEED --degerler 0.03 0.12   # denetleyici kararı
python3 ornekler/deney.py --hazir                                               # 12 hazır deney -> deneyler/
```

Her deney tek bir şeyi değiştirir. Aynı görevi birkaç farklı rastgele senaryoyla koşar ve sonucu tabloya ve grafiğe
döker: teslim oranı, ezilen, düşen ve vakumla tutulamayan küpler, simülasyon hızı. Sonuçlar ve özet
[`deneyler/OZET.md`](deneyler/OZET.md) dosyasında (`python3 deneyler/ozet.py` günceller).

## Klasörler

| Klasör | İçerik |
|---|---|
| `dobot_twin/` | **İkizin kendisi.** `params.py` (bütün sayılar tek yerde) · `scene.py` (parametreden MuJoCo sahnesi) · `kinematics.py` (kolun ileri/ters kinematiği) · `sim.py` (zaman adımı, kol hareketi, vakum, bant, kamera kusurları, olay kaydı) |
| `cell/` | **Ortak arayüz.** `api.py`: denetleyicinin konuştuğu tek arayüz (`SimCell` = ikiz). `ros_cell.py`: aynı arayüzün gerçek hücre (ROS 2) karşılığı. `controller_baseline.py`: basit, bilerek iyileştirilmeye açık bırakılmış denetleyici |
| `ornekler/` | Çalıştırılabilir örnekler ve deney ortamı |
| `deneyler/` | Hazır deneylerin sonuçları (tablo + grafik + ham veri) |
| `canli/` | **Canlı ikiz:** gerçek kameradan küpleri bulup RViz'de gösteren ROS 2 düğümü + donanımsız deneme için gerçek bir kamera karesi |
| `ros/` | İkizin ROS 2 yüzü: gerçek sürücülerle aynı topic ve servisleri yayınlar |
| `tests/` | Kinematik, kavrama, bant, kamera izdüşümü testleri |
| `assets/meshes/` | Kol meshleri ([magician_ros2](https://github.com/jkaniuka/magician_ros2) DAE dosyalarından STL'e dönüştürüldü, MIT) |

## Kendi projeniz için

Yapay zeka asistanınıza şunu verin:

> Bu depodaki `IKIZ_REHBERI.md` dosyasını baştan sona oku. Ben **[sistemim: ör. sabit kanatlı bir İHA]** için bir
> dijital ikiz kurmak istiyorum. Cevaplamak istediğim soru: **[ör. CG kayması ve servo gecikmesi irtifa tutmayı
> nasıl etkiler?]**. Elimdeki ölçümler: **[ör. ağırlık, kanat ölçüleri, uçuş kaydı]**. Rehberdeki adımları izleyerek
> önce bana soruların, sonra bir plan, sonra çalışan en basit ikiz.

Rehber, asistanın önce doğru soruları sormasını, uygun fizik motorunu seçmesini ve bu depodaki katman yapısını
(parametreler → sahne → fizik → aktüatör → sensör → görev → ortak arayüz → deney → canlı ikiz) sizin sisteminize
taşımasını sağlar.

## Lisans

Kod ve belgeler kamu malıdır ([The Unlicense](https://unlicense.org)): izin istemeden, isim vermeden, her amaçla
kopyalayabilir, değiştirebilir, dağıtabilirsiniz. Tek istisna `assets/meshes/` altındaki kol meshleri:
[magician_ros2](https://github.com/jkaniuka/magician_ros2) projesinden türetildiler ve onun MIT lisansı altında
kalıyorlar (`assets/meshes/LICENSE-magician_ros2`).
