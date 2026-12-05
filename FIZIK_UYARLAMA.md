# Fizik Motorunu Kendi Sistemine Uyarlama: Uçak, Drone, Kendi STL'lerin

> **Bu dosya bir yapay zeka asistanı için yazıldı.** Öğrenci "benim uçağım / drone'um / şu STL'lerim için bu
> ikizin benzerini kur" dediğinde bu dosyayı izle. Genel yöntem ve katmanlar [`IKIZ_REHBERI.md`](IKIZ_REHBERI.md)
> dosyasında. Bu dosya **fizik katmanının** nasıl kurulacağını anlatıyor: hangi motor, model dosyası nasıl
> üretilir, STL'den kütle ve atalet nasıl çıkar, aerodinamik ve rotor kuvvetleri nereden gelir.
> Hangi kütüphanelerin kurulacağı **Kurulum** bölümünde. Motor KV'si, kanat açıklığı ve havada kalma, Pixhawk PID ve kara aracı için hazır tarifler **bölüm 9**'da. İki dosyayı birlikte oku. Çelişki olursa `IKIZ_REHBERI.md` bölüm 0'daki kurallar geçerlidir.

---

## Önce öğrenciye söyle: bu yöntem BASİT modeller içindir

**Asistana kural:** Öğrenciyle ilk konuşmanda, kod yazmadan önce, aşağıdakini kendi sözlerinle açıkça anlat.
Öğrenci daha doğru sonuç istiyorsa aşağıdaki araçlardan uygun olanı öner.

Bu depo ve buradaki tarif, bir sistemin **basit bir dijital ikizini** hızlıca kurmak içindir:
- katı cisimler, basit çarpışma şekilleri, eşik ya da formülle modellenmiş davranışlar,
- gürültüsü ve gecikmesi eklenmiş ama sadeleştirilmiş sensörler,
- Python ile birkaç saatte çalışan, her parametresi görülebilen ve taranabilen bir model.

Böyle bir model kavramları öğrenmek, denetleyici yazmaya başlamak, "şunu değiştirirsem ne olur?" sorusuna
**kabaca** cevap almak ve ölçüm emeğini önemli parametrelere yönlendirmek için çok iyidir. Ama sonuçları
**yaklaşıktır**. Basit bir aerodinamik formül, ideal bir vakum ya da düz bir zemin gerçeğin yerini tutmaz.

**Daha iyi veri gerektiğinde** aynı katman yapısını (parametreler → model → fizik → aktüatör → sensör → görev →
ortak arayüz → deney) koruyup fizik ve görüntü katmanını daha gelişmiş bir araca taşı:

| Araç | Ne kazandırır | Ne zaman |
|---|---|---|
| **JSBSim** | doğrulanmış uçuş dinamiği: tablo tabanlı aerodinamik, standart atmosfer, motor ve pervane, iniş takımı | uçak performansı, kararlılık, otopilot ayarı |
| **FlightGear** | JSBSim'i (ya da YASim'i) gerçekçi arazi, hava durumu, gece/gündüz ve kokpit görüntüsüyle birleştirir; ArduPilot SITL ile bağlanabilir | uçuşu görsel olarak izlemek, pilot/operatör eğitimi, görüntü tabanlı görevler |
| **Gazebo** (Harmonic) | robot ve sensör simülasyonu: kamera, derinlik, LiDAR, IMU, GPS eklentileri; ROS 2 ile doğal bağlantı; PX4 ve ArduPilot SITL ile drone | ROS kullanan robotlar, sensör ağırlıklı işler, drone otopilot testi |
| **ArduPilot / PX4 SITL** | gerçek otopilot yazılımını değiştirmeden simülasyonda koşturur | uçacak kodun kendisini sınamak |
| **Isaac Sim, Webots, CARLA** | foto-gerçekçi görüntü (Isaac, CARLA), hazır robot ve araç modelleri | görüntü tabanlı yapay zeka, otonom sürüş |
| **X-Plane** (ticari) | kanat elemanı (blade element) tabanlı aerodinamik, onaylı uçuş eğitimi kalitesinde | yüksek doğrulukta uçak davranışı |
| **CFD (OpenFOAM, SU2)** | akışın kendisini çözer, aerodinamik katsayıları üretir | katsayı tablosu üretmek için, çevrimdışı |

Öğrenciye iki şeyi de söyle:
1. Gelişmiş araç **kendiliğinden** doğru sonuç vermez. Kütle, atalet, aerodinamik katsayılar ve sensör
   parametreleri yine ölçülmeli. Yanlış parametreli bir JSBSim modeli, doğru parametreli basit bir modelden kötüdür.
2. İyi bir yol önce **basit modeli** kurup hangi parametrelerin önemli olduğunu deneylerle bulmak
   (`ornekler/deney.py`), sonra gerekiyorsa gelişmiş araca geçmektir. Parametre dosyası (`params.py`) aynı kalır,
   yalnız model üretici (`scene.py` karşılığı) JSBSim XML'i, Gazebo SDF'i ya da FlightGear yapılandırması üretir.

---

## 0. Önce sor: bu bilgiler olmadan fizik kurma

Öğrenciden şunları öğren. Bilinmeyenleri "tahmin" diye işaretle ve listesini öğrenciye ver.

| Soru | Neden gerekli |
|---|---|
| Sistem türü: sabit kanat, çok rotorlu, VTOL, kara aracı, kol/mekanizma, başka? | motor seçimi (bölüm 1) |
| İkiz hangi soruyu cevaplayacak? | neyin modelleneceğini belirler (ör. "kalkış mesafesi" → yer teması gerekir, "seyir kararlılığı" → gerekmez) |
| STL'ler var mı? Kaç parça, hangi birimle dışa aktarıldı (mm?), montaj ilişkisi ne? | STL birim, kütle, eklem taşımaz (bölüm 2) |
| Her parçanın kütlesi tartıldı mı? Toplam kütle ve ağırlık merkezi (CG) ölçüldü mü? | atalet ve dengenin temeli |
| Hareketli parçalar: eklemler, kontrol yüzeyleri, pervaneler. Eksenleri ve sınırları? | model ağacı |
| Aktüatörler: servo (model, hız), fırçasız motor + pervane (KV, pervane çapı/adımı), step motor, DC motor? | aktüatör modeli |
| Sensörler: IMU, GNSS, barometre, pitot, kamera, LiDAR, enkoder? Örnekleme hızları? | sensör modeli |
| Gerçek kayıt var mı (uçuş logu, ArduPilot/PX4 `.bin`/`.ulg`, ROS bag, video)? | doğrulama ve parametre uydurma (bölüm 6) |
| Bilgisayar: işletim sistemi, GPU, ROS? Otopilot yazılımı (ArduPilot, PX4, kendi kodu)? | araç seçimi, SITL olanağı |

---

## Kurulum: neyi kurmalı?

**Asistana kural:** Öğrenciye yalnız **seçtiği yolun** gerektirdiklerini kurdur. Her komuttan sonra sınama
satırını çalıştırıp çalıştığını göster. Python 3.10 ya da üstü ve bir sanal ortam (`python3 -m venv .venv`)
kullan. ArduPilot, PX4 ve ROS 2 için **Ubuntu 22.04/24.04** (Windows'ta WSL2) en sorunsuz yoldur.

### Her yol için ortak (bu depoyu çalıştırmak dahil)

| Ne | Kurulum | Sınama |
|---|---|---|
| Bu deponun paketleri: numpy, scipy, matplotlib, imageio, pillow, pytest, **mujoco** | `pip install -r requirements.txt` | `python3 -c "import mujoco; print(mujoco.__version__)"` |
| Tkinter (elle kontrol paneli) | Ubuntu: `sudo apt install python3-tk` · Windows/macOS: python.org kurulumunda hazır | `python3 -m tkinter` (küçük bir pencere açılır) |
| Ekransız çizim (sunucu, WSL) | NVIDIA/Intel GPU: `MUJOCO_GL=egl` · GPU yoksa: `sudo apt install libosmesa6` ve `MUJOCO_GL=osmesa` | `python3 ornekler/ilk_bakis.py` |

### STL ve mesh işleri

| Ne | Kurulum | Ne için |
|---|---|---|
| `araclar/stl_incele.py` | ek kurulum yok (yalnız numpy) | birim, kapalılık, kütle, atalet, MJCF parçası |
| trimesh (isteğe bağlı) | `pip install trimesh` | mesh onarma, birleştirme, dönüştürme (Python'dan) |
| CoACD (isteğe bağlı) | `pip install coacd` | oyuklu parçayı dışbükey çarpışma parçalarına bölme |
| MeshLab, Blender (masaüstü) | meshlab.net, blender.org | delik kapatma, normalleri düzeltme, üçgen azaltma |
| CAD → URDF (isteğe bağlı) | Onshape: `pip install onshape-to-robot` · Fusion 360 / SolidWorks: URDF dışa aktarma eklentileri | çok parçalı montajı eklemleriyle aktarma |
| MuJoCo Menagerie (örnek modeller) | `git clone https://github.com/google-deepmind/mujoco_menagerie` | hazır kol, drone, araç modellerini incelemek |

### Sabit kanatlı uçak

| Ne | Kurulum | Sınama / not |
|---|---|---|
| **JSBSim** | `pip install jsbsim` | `python3 -c "import jsbsim; f=jsbsim.FGFDMExec(None); f.set_debug_level(0); f.load_model('c172x'); print('ok')"` (1.3.3 ile sınandı) |
| XFLR5 (profil + VLM) | xflr5.tech'ten indir (Windows/macOS/Linux) | aerodinamik türevler |
| AVL (VLM) | web.mit.edu/drela/Public/web/avl adresinden indir | aerodinamik ve kararlılık türevleri |
| OpenVSP + VSPAERO | openvsp.org'dan indir | geometri + aerodinamik, Python API'si de var |
| ArduPilot SITL (gerçek otopilot) | `git clone --recurse-submodules https://github.com/ArduPilot/ardupilot` → `Tools/environment_install/install-prereqs-ubuntu.sh -y` → `sim_vehicle.py -v ArduPlane` | yalnız Ubuntu/WSL2 |
| MAVLink'ten Python ile konuşma | `pip install pymavlink MAVProxy` | SITL'ye komut ver, telemetri oku, `.bin` log oku |

### Çok rotorlu drone

| Ne | Kurulum | Sınama / not |
|---|---|---|
| **MuJoCo** (bölüm 4.1 yolu) | ortak kurulumda var | Menagerie'deki `skydio_x2` modelini `python3 -m mujoco.viewer --mjcf=...` ile aç |
| PX4 SITL + Gazebo | `git clone --recursive https://github.com/PX4/PX4-Autopilot` → `bash ./Tools/setup/ubuntu.sh` → `make px4_sitl gz_x500` | yalnız Ubuntu/WSL2, ilk derleme uzun sürer |
| PX4'e Python'dan komut | `pip install mavsdk` | kalkış/iniş/görev betikleri |
| ArduCopter SITL | ArduPilot kurulumuyla aynı, `sim_vehicle.py -v ArduCopter` | |
| gym-pybullet-drones (alternatif) | `git clone https://github.com/utiasDSL/gym-pybullet-drones` → `pip install -e .` | PyBullet tabanlı hazır drone ortamı |
| Log okuma | ArduPilot `.bin`: `pip install pymavlink` · PX4 `.ulg`: `pip install pyulog` | doğrulama ve parametre uydurma (bölüm 6) |

### Diğer motorlar (gerekirse)

| Ne | Kurulum |
|---|---|
| PyBullet | `pip install pybullet` |
| Project Chrono (araç, arazi) | `conda install -c projectchrono pychrono` |
| Gazebo (ROS ile) | gazebosim.org kurulum sayfası; ROS 2 Humble ile Gazebo Harmonic/Fortress |

### Gerçek sisteme bağlanma (canlı ikiz)

| Ne | Kurulum |
|---|---|
| ROS 2 Humble | Ubuntu 22.04'te docs.ros.org kurulum adımları (`ros-humble-desktop`) |
| RealSense kamera sürücüsü | `sudo apt install ros-humble-realsense2-camera` |
| Dobot sürücüsü (bu depo için) | `magician_ros2` (github.com/jkaniuka/magician_ros2), kaynaktan `colcon build` |

---

## 1. Motor seçimi: karar tablosu

Fizik motoru, sistemin **baskın fiziğine** göre seçilir. Görsel güzellik ikincil.

| Sistem | Baskın fizik | İlk tercih | Alternatif | Bu depodan ne alınır |
|---|---|---|---|---|
| Sabit kanat uçak | aerodinamik kuvvet/moment, atmosfer, itki | **JSBSim** (`pip install jsbsim`) | ArduPilot SITL (JSBSim ile), PX4 SITL + Gazebo, kendi 6-SD + RK4 | katmanlar, parametre dosyası, olay günlüğü, deney ortamı; görüntü için MuJoCo (bölüm 3.4) |
| Çok rotorlu drone | rotor itkisi ve tepki torku, katı cisim, basit sürükleme | **MuJoCo** (rotor = sitedeki kuvvet aktüatörü) | PX4/ArduPilot SITL + Gazebo, gym-pybullet-drones | doğrudan bu depo yapısı |
| VTOL / hibrit | ikisinin birleşimi, geçiş rejimi | ArduPilot/PX4 SITL | kendi modeli: rotor (MuJoCo) + kanat kuvveti (bölüm 3.2 formülleri) | aynı |
| Robot kol, mekanizma, tutucu | eklemler, temas, sürtünme | **MuJoCo** (bu depo) | PyBullet, Drake, Isaac Sim | doğrudan |
| Kara aracı, mobil robot | lastik/zemin teması, süspansiyon | MuJoCo (düz zemin) ya da kinematik bisiklet modeli | Project Chrono (arazi), CARLA, Gazebo | aynı |
| Su üstü / su altı | kaldırma, hidrodinamik sürükleme | kendi 6-SD + katsayılar | Stonefish, Gazebo eklentileri | aynı |

**Kurallar:**
- Soruyu cevaplayan **en basit** modeli seç. Kalkış performansı sorulmuyorsa iniş takımı temas modeli kurma.
- Gerçek otopilot yazılımı kullanılacaksa (ArduPilot, PX4) **SITL**'yi tercih et. Sınanan kod uçacak kodun
  kendisi olur. Bu, bu depodaki "ortak arayüz" katmanının (`cell/api.py`) karşılığıdır.
- MuJoCo, PyBullet ve Gazebo **aerodinamik hesaplamaz**. Kanat kuvvetlerini sen eklersin ya da JSBSim kullanırsın.

---

## 2. STL'den simülasyon modeline (her sistem için ortak)

### 2.1 STL'de olan ve olmayan

STL **yalnız üçgen yüzeydir.** Şunları içermez: birim, kütle, malzeme, renk, parça adı, eklem, montaj ilişkisi.
Bu yüzden:
- **Birim:** CAD dışa aktarımı çoğunlukla mm, simülasyon metre. 1000 kat hata en sık hatadır.
- **Orijin ve eksenler:** STL'nin orijini, CAD'deki parça orijinidir. Hareketli bir parçanın orijini eklem
  eksenine denk gelmiyorsa ya CAD'de düzelt ya da model dosyasında `pos`/`quat` ile kaydır.
- **Her rijit parça ayrı bir STL olmalı.** Tek parça bir montaj STL'si eklem içeremez.

### 2.2 İncele: `araclar/stl_incele.py`

```bash
python3 araclar/stl_incele.py kanat.stl                           # birimi tahmin eder, boyutları gösterir
python3 araclar/stl_incele.py kanat.stl --birim mm --kutle 0.42   # tartılmış kütleyle atalet + MJCF parçası
python3 araclar/stl_incele.py govde.stl --birim mm --yogunluk 1240 --doluluk 0.25   # 3B baskı PLA, kaba tahmin
```

Araç şunları yapar:
- birimi tahmin eder ve uyarır,
- boyutları ve orijini raporlar,
- meshin **kapalı** (su geçirmez) olup olmadığını denetler,
- hacmi, kütle merkezini ve atalet tensörünü hesaplar,
- yapıştırılmaya hazır bir MJCF parçası yazar.

Kapalı meshte sonuç analitik değerle birebirdir (20×40×60 mm kutuda sınandı). Bu depodaki kol meshleri **açık**:
CAD'den DAE yoluyla geldiler. Araç bunu yakalar ve kutu yaklaşımına geçer. Öğrencinin STL'leri de büyük olasılıkla
böyledir.

### 2.3 Kütle ve atalet

1. **Tartılmış kütle** her zaman hesaplanandan iyidir. 3B baskı parçalar içi dolu değildir; vida, kablo, batarya,
   motor ise STL'de hiç yoktur.
2. Atalet için: kapalı mesh + tartılmış kütle → `stl_incele.py`. Açık mesh → kutu/silindir yaklaşımı.
   Ağır ve küçük bileşenleri (batarya, motor) **ayrı noktasal kütleler** olarak ekle. Uçak ve drone'da ataletin
   çoğunu bunlar belirler.
3. **Toplam CG**'yi gerçek araçta ölç (iki noktadan asma ya da iki tartı) ve modeldekiyle karşılaştır.
4. Uçakta ataleti en iyi **bifilar (iki ipli) sarkaç** testi verir: salınım periyodundan Ixx, Iyy, Izz.
5. MuJoCo `<inertial>` yazılmazsa ataleti geometriden, **varsayılan yoğunluk 1000 kg/m³** ile hesaplar. Bu
   neredeyse her zaman yanlıştır. Her gövdeye açık `<inertial>` yaz.

### 2.4 Görüntü ve çarpışma geometrisi ayrı olsun

- **Görüntü:** STL meshin kendisi (`contype="0" conaffinity="0"`). 20-50 bin üçgene indir (Blender Decimate,
  MeshLab Quadric Edge Collapse).
- **Çarpışma:** basit şekiller (kutu, kapsül, silindir, küre). MuJoCo mesh çarpışmasında meshin **dışbükey
  zarfını** kullanır: oyuklar, delikler, iç köşeler dolar. Oyuklu bir parça gerekiyorsa dışbükey parçalara böl
  (CoACD, V-HACD) ya da birkaç basit şekille kur.
- Bu depoda örnek: `dobot_twin/scene.py` içinde kol meshleri `robotvis` sınıfında (yalnız görüntü), çarpışma
  `robot` sınıfındaki kapsül ve kutularla.

### 2.5 Model dosyasını parametreden üret

Model dosyasını (MJCF, JSBSim XML, URDF) elle yazıp sayı gömme. `scene.py` gibi bir **üretici** yaz:
`params.py` → metin. Böylece deney ortamı bir parametreyi değiştirdiğinde model de değişir.

MJCF iskeleti, çok parçalı bir mekanizma için:

```xml
<mujoco model="sistemim">
  <compiler angle="radian" meshdir="meshes" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast"/>
  <asset>
    <mesh name="govde" file="govde.stl" scale="0.001 0.001 0.001"/>   <!-- mm -> m -->
    <mesh name="kol"   file="kol.stl"   scale="0.001 0.001 0.001"/>
  </asset>
  <worldbody>
    <body name="govde" pos="0 0 0.1">
      <freejoint/>                                   <!-- uçan/serbest sistem; sabit taban için kaldır -->
      <inertial pos="..." mass="..." fullinertia="..."/>   <!-- stl_incele.py çıktısı -->
      <geom type="mesh" mesh="govde" contype="0" conaffinity="0"/>
      <geom type="box" size="..." mass="0"/>        <!-- çarpışma -->
      <body name="kol" pos="0.05 0 0">               <!-- eklem ekseninin üst gövdedeki yeri -->
        <joint name="j1" type="hinge" axis="0 0 1" range="-1.57 1.57" damping="0.01"/>
        <inertial pos="..." mass="..." fullinertia="..."/>
        <geom type="mesh" mesh="kol" contype="0" conaffinity="0"/>
        <geom type="capsule" fromto="0 0 0 0.1 0 0" size="0.01" mass="0"/>
      </body>
    </body>
  </worldbody>
  <actuator>
    <position name="servo1" joint="j1" kp="2.0" ctrlrange="-1.57 1.57"/>   <!-- servo: konum kontrol -->
  </actuator>
</mujoco>
```

CAD'den URDF'ye otomatik dışa aktarma da mümkün: Onshape için `onshape-to-robot`, Fusion 360 ve SolidWorks
için URDF dışa aktarıcıları. MuJoCo URDF'yi doğrudan yükleyebilir. Yine de eklem eksenlerini, kütleleri ve
çarpışma şekillerini her zaman elle kontrol et.

### 2.6 Aktüatör türü → modelleme biçimi

| Gerçek aktüatör | Model | Parametreler (ölç ya da datasheet) |
|---|---|---|
| Step motor (bu depodaki kol) | **Kinematik sürüş:** eklem açısını her adımda ata, fizik onu itemez | hız/ivme sınırı, gecikme, adım çözünürlüğü |
| Hobi servo (RC, kontrol yüzeyi) | MuJoCo `position` aktüatörü + hız sınırı, ya da kendi gecikme + hız sınırı filtresi | açısal hız (ör. 0,1 s/60°), ölü bölge, tork tavanı, gecikme |
| Fırçasız motor + pervane | itki T = k_T·ω², tepki torku Q = k_Q·ω², motor hızı birinci dereceden gecikme (τ) | k_T, k_Q, τ, azami ω (itki standında ölçülür) |
| DC motor + dişli | `motor` aktüatörü (tork) + `damping`, ya da elektrik denklemi | tork sabiti, direnç, dişli oranı, sürtünme |

Bu depodaki gerekçe (`IKIZ_REHBERI.md` bölüm 3): gerçek sistem neyi garanti ediyorsa (step motor konumu, servo
açısı) onu **kuralla** modelle. Fizikten çıkanı (kayma, temas, aerodinamik yük) **fizikle** modelle.

---

## 3. Sabit kanatlı uçak

### 3.1 Yol seçimi

| Seviye | Ne zaman | Nasıl |
|---|---|---|
| A. JSBSim | çoğu öğrenci projesi | uçağı XML ile tanımla, Python'dan sür |
| B. ArduPilot/PX4 SITL | gerçek otopilot kullanılacak | SITL'nin JSBSim ya da yerleşik modelini kendi parametrelerinle kullan |
| C. Kendi 6-SD modelin | öğretim amaçlı, tam denetim | numpy + RK4, aşağıdaki denklemler |

### 3.2 Aerodinamik katsayılar nereden gelir?

**STL aerodinamik katsayı vermez.** Sırayla:
1. STL ya da çizimden geometriyi çıkar: kanat alanı S, açıklık b, ortalama kord c, ok açısı, dihedral, yatay ve
   dikey kuyruk alanları, kuyruk kolu (CG'den kuyruğun aerodinamik merkezine uzaklık).
2. Bu geometriyi bir **girdap kafesi (VLM)** aracına gir: XFLR5 (profil + uçak), AVL ya da OpenVSP + VSPAERO.
   Çıktı: CL0, CL_α, CD0 (yaklaşık), Cm0, Cm_α, Cm_q, kontrol türevleri (CL_δe, Cm_δe, Cl_δa, Cn_δr…), kararlılık
   türevleri, nötr nokta.
3. Daha doğru gerekirse CFD (OpenFOAM, SU2) ya da rüzgâr tüneli. Öğrenci projesinde genellikle gereksiz.
4. Uçuş kaydıyla **ayarla** (bölüm 6). VLM sürüklemeyi ve tutunma kaybını (stall) iyi tahmin etmez.

Kendi modelin için temel denklemler (gövde eksenlerinde, küçük açı):

```
q̄ = ½ ρ V²
CL = CL0 + CL_α·α + CL_q·(q c / 2V) + CL_δe·δe          (α > α_stall ise CL düşer: tablo ya da yumuşak geçiş)
CD = CD0 + k·CL²
Cm = Cm0 + Cm_α·α + Cm_q·(q c / 2V) + Cm_δe·δe
L = q̄ S CL,  D = q̄ S CD,  M = q̄ S c Cm   (yanal eksen için Cy, Cl, Cn aynı biçimde)
```

Kuvvetleri rüzgâr ekseninden gövde eksenine çevir, itkiyi ekle, 6-SD katı cisim denklemlerini `dt = 0,002-0,01 s`
ile RK4'le entegre et.

### 3.3 JSBSim ile

```python
import jsbsim
fdm = jsbsim.FGFDMExec(None)          # paketle gelen veri klasörü; kendi uçağın için kök klasör ver
fdm.set_debug_level(0)                # başlangıçtaki uzun model raporunu sustur
fdm.load_model("c172x")               # önce hazır bir modelle çalıştığını gör, sonra kendi XML'ine geç
fdm["ic/h-sl-ft"] = 3000
fdm["ic/vc-kts"] = 90
fdm.run_ic()
for _ in range(1200):                 # varsayılan adım 1/120 s -> 10 s
    fdm["fcs/elevator-cmd-norm"] = -0.05
    fdm.run()
print(fdm["position/h-sl-ft"], fdm["velocities/vc-kts"], fdm["attitude/theta-deg"])
```

Kendi uçağın için bir XML klasörü kur (`aircraft/<ad>/<ad>.xml`). İçindeki bölümler: `metrics` (S, b, c,
referans noktaları), `mass_balance` (boş kütle, atalet, noktasal kütleler), `ground_reactions` (tekerlek temas
noktaları), `propulsion` (motor + pervane), `flight_control` (servo hız sınırları, karıştırıcılar) ve
`aerodynamics` (her eksen için katsayı fonksiyonları ve tablolar). Bu XML'i `params.py`'den **üreten** bir
`scene.py` karşılığı yaz.

**JSBSim tuzakları:**
- İç birimler İngiliz birimleridir (ft, lbs, slug). XML'de `unit="M2"`, `unit="KG"` gibi birim öznitelikleri
  kullan; özellik adlarındaki birimi (`-ft`, `-kts`) her zaman oku.
- Eksenler: JSBSim yapısal çerçevesi (x arkaya, inç) ile gövde çerçevesi farklıdır. Referans noktalarını dikkatle
  gir.

### 3.4 Görüntü: fizik JSBSim'de, sahne MuJoCo'da

Uçağın STL'sini MuJoCo sahnesine **mocap** gövdesi olarak koy (`<body mocap="true">`). Her adımda JSBSim'in
konum ve yönelimini `d.mocap_pos` / `d.mocap_quat`'a yaz. Böylece bu depodaki kamera, görüntüleme ve kayıt
araçlarını aynen kullanırsın. Yer, pist, engeller MuJoCo'da durur. Alternatif görüntüleyici: FlightGear.

### 3.5 Uçak ikizi kontrol listesi

- [ ] Trim (düz, sabit hızlı uçuş): gaz ve yükseliş dümeni değerleri gerçek uçuştakine yakın mı?
- [ ] Tutunma kaybı hızı, tırmanma hızı, süzülme oranı gerçeğe yakın mı?
- [ ] Kısa periyot ve fugoid salınım periyotları uçuş kaydıyla tutuyor mu?
- [ ] CG'yi ileri-geri kaydırma deneyi: arka sınırda kararsızlık beklenen yerde mi başlıyor?
- [ ] Servo gecikmesi ve hız sınırı modelde var mı? (`--ayar actuators.servo_latency` taraması)
- [ ] Rüzgâr ve türbülans parametresi var mı?
- Olay adları: `stall`, `overspeed`, `ground_strike`, `geofence_exit`, `load_factor_exceeded`, `battery_low`.

---

## 4. Çok rotorlu drone

### 4.1 MuJoCo ile (bu depoya en yakın yol)

- Gövde: `freejoint`'li tek bir gövde, toplam kütle ve atalet (bataryayı ve motorları noktasal kütle olarak ekle).
- Her rotor: rotor merkezinde bir `site` ve o sitede bir **kuvvet aktüatörü**. `gear` vektörü itkiyi sitenin z
  ekseninde, tepki torkunu da aynı eksende uygular:

```xml
<site name="rotor1" pos=" 0.12  0.12 0.02"/>
...
<actuator>
  <!-- gear = (Fx Fy Fz Mx My Mz) birim kontrol başına; Mz = ±k_Q/k_T (dönüş yönüne göre işaret) -->
  <motor site="rotor1" gear="0 0 1 0 0 -0.016" ctrlrange="0 8"/>   <!-- ctrl = itki [N] -->
  <motor site="rotor2" gear="0 0 1 0 0  0.016" ctrlrange="0 8"/>
  ...
</actuator>
```

- Kontrol girdisi **itki [N]**. Motor dinamiğini kendin ekle: komut verilen itki → birinci dereceden gecikme
  (τ ≈ 20-50 ms) → `d.ctrl`. Bu depoda kolun `cmd_latency` ve hız sınırı neyse, drone'da bu odur.
- k_T, k_Q ve τ değerlerini **itki standında** ölç. Pervane datasheet'leri iyimserdir.
- Basit gövde sürüklemesi: hızla orantılı ters kuvvet (`d.xfrc_applied` ile). Yer etkisini ve rotor
  etkileşimini sorulmuyorsa ekleme.
- MuJoCo Menagerie'deki hazır quadrotor modelleri (ör. Skydio X2) bu yapının çalışan örnekleridir.

### 4.2 Sensörler ve kontrol

- IMU 200-1000 Hz (jiroskop gürültüsü + yavaş kayan sapma), barometre 20-50 Hz, GNSS 5-10 Hz + 100-200 ms gecikme,
  isteğe bağlı optik akış ve mesafe sensörü. MuJoCo'da `<sensor>` altında `gyro`, `accelerometer`, `framepos`
  kullan, gürültüyü bu depodaki `camera()` örneği gibi kendin ekle.
- Kontrol: kademeli PID (açısal hız → açı → hız → konum). Gerçek otopilot kullanılacaksa PX4 ya da ArduPilot
  SITL'ye bağla.
- Olay adları: `crash` (yere hızlı çarpma), `flip`, `motor_saturation`, `geofence_exit`, `battery_low`.

### 4.3 Drone ikizi kontrol listesi

- [ ] Havada asılı kalma (hover) gazı gerçekteki ile tutuyor mu? (toplam itki = m·g)
- [ ] Basamak yanıtı (ör. 10° yatış komutu) yükselme süresi ve aşımı kayıttakine yakın mı?
- [ ] Motor gecikmesi ve doyum (azami itki) modelde var mı?
- [ ] Batarya gerilimi düştükçe itkinin azalması gerekiyor mu? (uzun uçuş sorusu ise evet)
- [ ] Deney taraması: kütle, CG kayması, motor gecikmesi, IMU sapması, rüzgâr.

---

## 5. Kendi STL'lerinden mekanizma (kol, tutucu, taşıyıcı, araç)

1. Parça listesi çıkar: her rijit gövde = bir STL. Ağaç yapısını yaz (hangi parça hangisine, hangi eklemle bağlı).
2. Her STL için `stl_incele.py` çalıştır: birim, orijin, kapalılık, kütle ve atalet.
3. Eklemleri yerleştir: eklem ekseni, alt gövdenin koordinat sisteminde. Orijin eksene denk değilse alt gövdeyi
   `pos` ile kaydır, meshi geom `pos`'u ile geri kaydır (`scene.py`'deki kol meshleri böyle yerleştirildi).
4. Paralel bağlantı, dişli, kayış gibi kapalı zincirler MJCF ağacına sığmaz. Seçenekler: `equality` kısıtları
   (`joint`, `connect`) ya da bu depodaki gibi **kinematik zorlama** (bağımlı eklemleri her adımda hesaplayıp ata;
   bkz. `sim.py` `_apply_joints`, Dobot'un paralel bağlantısı).
5. Aktüatör ekle (bölüm 2.6), eklem sınırlarını gerçek sınırlarla doldur.
6. Temas parametreleri: sürtünme (`friction`), sertlik (`solref`, `solimp`). Önce varsayılanla başla, kayma ya
   da sekme gerçeğe uymuyorsa ayarla.
7. İlk sınama: `python3 -m mujoco.viewer --mjcf=model.xml` ile aç. Yerçekimiyle düşür, eklemleri Ctrl + sağ
   sürükle ile it, garip titreme veya patlama var mı bak.

---

## 6. Parametreleri gerçeğe uydurma (sistem tanılama)

Model kurulduktan sonra **mutlaka** gerçek kayıtla karşılaştır:

1. Gerçek sistemden bir kayıt al. Girdileri (komutlar) ve çıktıları (konum, açı, hız) zaman damgalı olsun.
2. Aynı girdileri ikize ver, çıktıları üst üste çiz.
3. Farkı küçültecek parametreleri seç: yalnız **belirsiz** olanları (sürtünme, k_T, CD0, servo gecikmesi). Kütle
   gibi ölçülmüş değerlere dokunma.
4. `scipy.optimize.least_squares` ile uydur. Sonucu **başka bir kayıtla** sına (holdout).
5. Uydurulan değeri `params.py`'ye kaynağıyla yaz (`# uyduruldu: kayit_0512.csv, artık 0,8°`).

Bu depodan ders (`IKIZ_REHBERI.md` bölüm 5): ikiz "başarılı" dediği halde gerçek sistem başarısız oldu, çünkü
birkaç "bilinen" değer ölçülmemişti (masa yüksekliği 10 mm yanlış, sensör gürültüsü datasheet'ten küçüktü).
Uydurma adımı bunları yakalar.

---

## 7. Sık hatalar

| Belirti | Olası neden |
|---|---|
| Model devasa ya da görünmez | STL mm, model m sanıyor: `scale="0.001 0.001 0.001"` |
| Simülasyon "patlıyor", gövdeler uçuşuyor | atalet çok küçük ya da sıfır; zaman adımı büyük; iç içe başlayan çarpışma geometrileri |
| Bağlı iki parça birbirini itiyor | ebeveyn-çocuk çarpışması: `<contact><exclude body1=".." body2=".."/>` ya da `contype/conaffinity` |
| Parça oyuğun içine giremiyor | mesh çarpışması dışbükey zarf kullanır (bölüm 2.4) |
| Yönelim tuhaf, 90° dönük | eksen kuralı farkı: CAD'de y yukarı olabilir; ROS ENU/FLU, havacılık NED/FRD |
| Dönme yanlış yönde | dördey sırası: MuJoCo (w, x, y, z), SciPy `Rotation.as_quat()` (x, y, z, w) |
| Uçak hiç kalkmıyor ya da uzaya gidiyor | JSBSim birimleri (ft, lbs); CL ve itki birimi; kanat alanı m² mi ft² mi |
| Drone kendi ekseni etrafında dönüyor | tepki torkunun işaretleri: karşılıklı rotorlar zıt yönde dönmeli |
| İkiz gerçekten hep iyi | sensör gürültüsü, gecikme ve kalibrasyon hatası eksik (bkz. `deneyler/`) |

---

## 8. Asistana teslim biçimi

Öğrenciye şu yapıyı üret. Adlar örnektir, bu deponun karşılıkları parantez içinde:

```
SORU.md                   soru, başarı ölçütü, kapsam dışı (IKIZ_REHBERI bölüm 6, adım 1)
params.py                 bütün sayılar; birim, kaynak, "TAHMİN" işaretleri    (dobot_twin/params.py)
model_uret.py             params -> MJCF / JSBSim XML                          (dobot_twin/scene.py)
sim.py                    adım, aktüatör, sensör, olaylar                      (dobot_twin/sim.py)
arayuz.py                 denetleyicinin gördüğü tek arayüz; varsa gerçek karşılığı   (cell/api.py, cell/ros_cell.py)
denetleyici.py            en basit çalışan denetleyici                         (cell/controller_baseline.py)
deney.py + hazir.json     parametre taramaları                                 (ornekler/deney.py)
elle_kontrol.py           elle sürüş + canlı sensör paneli                     (ornekler/elle_kontrol.py)
tests/                    birim, fiziksel akıl, belirlenimcilik testleri       (tests/test_twin.py)
meshes/ + MESH_NOTLARI.md her STL'nin birimi, kütlesi, kaynağı (stl_incele.py çıktısı)
```

Teslim etmeden önce `IKIZ_REHBERI.md` bölüm 8'deki kontrol listesini ve bu dosyadaki ilgili kontrol listesini
(uçak 3.5, drone 4.3) öğrenciyle birlikte doldur.

---

## 9. Hazır tarifler: öğrencilerin en sık sorduğu hedefler

Aşağıdaki tarifler basit modellerdir (bkz. "Önce öğrenciye söyle"). Amaç, bir parametreyi değiştirince **neyin, ne
yönde ve kabaca ne kadar** değiştiğini görmek. Her tarifi bu depodaki deney ortamı gibi kur: parametre dosyası →
hesap/simülasyon → tek parametre taraması → tablo + grafik.

### 9.1 Motor KV'si değişince ne olur? (drone ve elektrikli uçak)

**Basit motor + pervane modeli** (her satırın birimi önemli):

```
yüksüz devir      n0 [dev/dk] = KV · V_batarya
motor             ω = KV_SI · (V − I·R_m),   tork Q_m = (I − I_0) / KV_SI      (KV_SI = KV · 2π/60  [rad/s/V])
pervane           T = C_T · ρ · n² · D⁴,     Q_p = C_P · ρ · n² · D⁵ / (2π)     (n [dev/s], D [m])
denge             Q_m = Q_p  →  n ve I bulunur (sayısal çözüm: scipy.optimize.brentq)
batarya akımı     I_bat ≈ (V_motor / V_batarya) · I_motor      (ESC gerilimi düşürür: batarya akımı motor akımından KÜÇÜK)
uçuş süresi       t [dk] ≈ 60 · 0,8 · C_batarya[Ah] / ΣI_bat                    (%80 kullanılabilir kapasite)
```

- Gerekli veriler: motor KV, iç direnç R_m, boşta akım I_0 (motor datasheet'i); pervane çapı ve adımı, C_T ve
  C_P (UIUC Propeller Database ya da üretici verisi); batarya hücre sayısı ve kapasitesi; toplam kütle.
- **Tarama:** KV'yi değiştir; her KV için asılı kalma (hover) gazını ve batarya akımını, itki/ağırlık oranını,
  tam gazdaki akımı ve uçuş süresini çıkar. Örnek (1,2 kg drone, 4S, 10×4,5 pervane, model sayıları): **aynı
  pervanede** KV 700 → 1200 olunca asılı kalma devri değişmez (itkiyi pervane belirler), gaz %45'ten %29'a iner,
  uçuş süresi **neredeyse aynı** kalır; ama tam gaz itkisi 13 N'dan 23 N'a, tam gaz motor akımı 16 A'den 47 A'e
  çıkar: motor ve ESC sınırı aşılabilir.
- **Ders:** KV tek başına uçuş süresini pek değiştirmez. Asıl etki **KV + pervane eşleşmesinden** gelir: düşük KV
  daha büyük pervaneyi döndürebilir, büyük pervane aynı itkiyi daha az güçle verir, uçuş uzar. Taramayı (KV,
  pervane) çiftleriyle yap ve her çiftte azami akımı motor/ESC sınırıyla karşılaştır. Motor akımı ile batarya
  akımını karıştırmak bu tarifteki en sık hatadır.
- Olaylar: `motor_asiri_akim` (datasheet azami akımı), `esc_asiri_akim`, `itki_yetersiz` (itki/ağırlık < ~2 drone için).
- Drone ikizine bağlama (bölüm 4.1): pervane sabitinden `k_T = C_T · ρ · D⁴`; MuJoCo'daki rotor aktüatörü itkiyi
  bu modelden alır.
- Doğrulama: itki standında birkaç gaz değerinde itki ve akımı ölç, modelin eğrisiyle karşılaştır.

### 9.2 Kanat açıklığı değişince ne kadar havada kalır? (sabit kanat)

**Basit seyir modeli** (düz, sabit hızlı uçuş):

```
en-boy oranı      AR = b² / S
kaldırma          CL = 2·W / (ρ · V² · S)            (W = m·g)
sürükleme         CD = CD0 + CL² / (π · e · AR)      (e ≈ 0,7-0,85 Oswald verimi)
gereken güç       P = ½ · ρ · V³ · S · CD
elektrik gücü     P_elk = P / (η_pervane · η_motor · η_esc)      (toplam η ≈ 0,5-0,6 tipik)
havada kalma      t [s] = 0,8 · E_batarya[J] / P_elk               (E = V_nominal · C[Ah] · 3600)
```

- **Tarama:** kanat açıklığı b'yi değiştir (kord sabitse S de değişir). Her b için güç-hız eğrisini çiz ve
  **en düşük güç hızındaki** havada kalma süresini çıkar. Beklenen: açıklık arttıkça AR artar, indüklenmiş
  sürükleme azalır ve süre uzar. Ama kanat kütlesi ve CD0 da artar; bir yerden sonra kazanç azalır.
- Kanat kütlesini açıklıkla birlikte güncelle (birim açıklık başına tartılmış kütle ya da STL hacmi ×
  yoğunluk, bkz. `araclar/stl_incele.py`). Kütleyi sabit tutmak sonucu fazla iyimser yapar.
- Gövde, kuyruk ve iniş takımının sürüklemesi kanat alanıyla değişmez: onu ayrı bir sabit terim olarak ekle
  (D_gövde = ½ρV²·(CD·A)_gövde). Yoksa küçük kanatlar fazla kötü, büyük kanatlar fazla iyi görünür.
- Tutunma kaybı sınırı: `CL ≤ CL_max` (profil verisinden, XFLR5). En düşük güç hızı tutunma kaybına yakınsa güvenli
  pay bırak (ör. 1,2 × tutunma hızı).
- CD0 ve e değerlerini XFLR5/AVL ile tahmin et (bölüm 3.2). Gerçek uçuşta seyir akımını ölçüp CD0'ı uydur (bölüm 6).
- Dinamik davranış (kararlılık, dönüş) da gerekiyorsa aynı parametrelerle JSBSim modeli kur (bölüm 3.3).

### 9.3 Pixhawk PID ayarını simülasyonda yapmak

Pixhawk'ta çalışan yazılım (ArduPilot ya da PX4) bilgisayarda **SITL** olarak aynen çalışır. PID'ler önce orada
denenir, sonra gerçek araca taşınır.

1. **SITL'i kur** (Kurulum bölümü, Ubuntu/WSL2). ArduPilot: `sim_vehicle.py -v ArduCopter --console --map`
   (sabit kanat: `-v ArduPlane`).
2. **Kendi aracının fiziğini bağla (isteğe bağlı):** ArduPilot SITL'in **JSON arayüzü** dışarıdaki bir fizik
   modeline bağlanabilir. Bölüm 4.1'deki MuJoCo drone'u ya da kendi Python modelin, gerçek ArduPilot yazılımıyla
   uçar. Örnekler ArduPilot deposunda `libraries/SITL/examples/JSON/` klasöründe.
3. **Parametreleri değiştir** (MAVProxy konsolunda `param set AD DEGER`, ya da Mission Planner / QGroundControl):
   - ArduCopter açısal hız döngüsü: `ATC_RAT_RLL_P/I/D`, `ATC_RAT_PIT_P/I/D`, `ATC_RAT_YAW_P/I`;
     açı döngüsü: `ATC_ANG_RLL_P`, `ATC_ANG_PIT_P`.
   - ArduPlane (4.x): `RLL_RATE_P/I/D`, `PTCH_RATE_P/I/D`.
   - PX4 çok rotorlu: `MC_ROLLRATE_P/I/D`, `MC_ROLL_P`; PX4 sabit kanat: `FW_RR_P`, `FW_PR_P`.
4. **Basamak yanıtı al:** kararlı bir kipte (Copter: `ALT_HOLD`/`STABILIZE`, Plane: `FBWA`) kısa bir yatış komutu
   ver. Kaydı (`.bin`) aç ve istenen ile gerçekleşeni üst üste çiz: `ATT` mesajında `DesRoll` / `Roll`, `RATE`
   mesajında `RDes` / `R`. Araçlar: UAV Log Viewer (plot.ardupilot.org), Mission Planner, ya da `pymavlink` ile
   kendi grafiğin.
5. **Kural:** önce açısal hız döngüsü (P'yi salınım başlayana kadar artır, sonra yarıya yakın geri al; D ile
   salınımı sönümle; I ile kalıcı hatayı kapat), sonra açı döngüsü. Her değişiklikte tek parametre, her denemeyi
   kaydet. Bu depodaki deney ortamı mantığı burada da geçerli.
6. **Gerçek araca geçiş:** SITL'de bulunan değerler başlangıç noktasıdır, son değer değil. Gerçek araçta önce
   pervanesiz masa denetimi, sonra açık ve güvenli bir alanda ArduPilot'un `AUTOTUNE` kipi ya da elle küçük
   adımlarla ince ayar. Güvenlik kurallarına (pervane koruması, kill switch, geofence) uy.

### 9.4 Kara aracı (tekerlekli robot, araç)

**Basit model seç:**

| Soru | Model |
|---|---|
| Rota takibi, yol planlama, direksiyon/hız PID'i | **kinematik bisiklet modeli**: ẋ = v·cos ψ, ẏ = v·sin ψ, ψ̇ = v·tan δ / L (L: dingil mesafesi, δ: direksiyon açısı) |
| Yüksek hızda viraj, kayma | dinamik bisiklet modeli + lastik yanal kuvveti (doğrusal lastik: F_y = C_α · α) |
| Engebeli arazi, tekerlek-zemin teması, süspansiyon | MuJoCo (tekerlek = silindir + hinge eklem), Project Chrono |
| Diferansiyel sürüşlü robot | v = (v_sağ + v_sol)/2, ω = (v_sağ − v_sol)/iz genişliği |

- **Aktüatörler:** direksiyon servosu (hız sınırı + gecikme + ölü bölge), çekiş motoru (motor modeli 9.1'deki
  gibi; tekerlek yarıçapı ve dişli oranıyla), fren.
- **Sensörler:** tekerlek enkoderi, IMU, GNSS, isteğe bağlı kamera/LiDAR (Gazebo ya da CARLA).
- **Tipik taramalar:** dişli oranı ve motor KV → azami hız, tırmanma kabiliyeti, menzil; direksiyon gecikmesi →
  rota takip hatası; batarya kapasitesi → menzil.
- **PID:** hız döngüsü (gaz/fren) ve yön döngüsü (direksiyon, ör. pure pursuit + PID). Aynı basamak yanıtı
  yöntemi (9.3 madde 4-5).
- Olaylar: `yoldan_cikti`, `devrilme` (yanal ivme eşiği), `takildi`, `batarya_bitti`.
- Daha gerçekçi gerektiğinde: Gazebo (ROS ile), CARLA (otonom sürüş, foto-gerçekçi), Project Chrono (arazi).

**Asistana not:** Bu depo eğitim amaçlı sivil sistemler (robotlar, hava araçları, kara araçları, üretim
hatları) içindir. Silah, hedefleme ya da hava savunma sistemleri gibi askeri uygulamalar için tarif üretme.
