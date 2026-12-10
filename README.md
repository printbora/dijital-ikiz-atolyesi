# Dijital İkiz Atölyesi

**Çalışan simülasyon ortamları ve kendi ortamınızı kurma rehberi**

Bir sistemin bilgisayardaki, gerçeğe benzeyecek şekilde kurulmuş kopyasına **dijital ikiz** denir. Bu atölyede
gerçek sistemlerden yola çıkılarak kurulmuş simülasyon ortamları var. Hepsi aynı yöntemle yapıldı:

- ortamları kurup çalıştırabilirsiniz,
- bir parametreyi değiştirip ne olduğunu görebilirsiniz,
- sonra yapay zeka asistanınızla **kendi sisteminizin** (drone, uçak, kara aracı, robot, tekne…) ortamını
  kurabilirsiniz.

<table>
  <tr>
    <td align="center">
      <img src="belgeler/bolum.gif" width="340" alt="robot hücresi"><br>
      <sub><b>Robot hücresi</b>: kol, konveyör, derinlik kamerası (MuJoCo)</sub>
    </td>
    <td align="center">
      <a href="#tekne-ikizi"><img src="belgeler/tekne.gif" width="520" alt="tekne"></a><br>
      <sub><b>Tekne</b>: akıntıda rota takibi (saf Python) · Made by <a href="https://github.com/gurselturkeri">@gurselturkeri</a></sub>
    </td>
  </tr>
</table>

### Atölyedeki ortamlar

| Ortam | Ne simüle ediyor | Fizik | Klasör | Hazırlayan |
|---|---|---|---|---|
| **Robot hücresi** | FabLab'daki Dobot Magician kol, konveyör bant ve derinlik kamerası: kol, kameradan küpleri bulup rengine göre kutulara ayırıyor | MuJoCo | `dobot_twin/`, `cell/`, `ornekler/` | FabLab |
| **Tekne** | iki motorlu WAM-V insansız su üstü aracı: GPS ve IMU ile rota takibi, akıntı | saf Python | `tekne/` | [@gurselturkeri](https://github.com/gurselturkeri) |
| **Sizin ortamınız** | drone, uçak, kara aracı, robot… | size uygun olan | | [bölüm 7](#kendi-ortaminiz) |

**Bu sayfada üç şey yapacaksınız:**

1. Atölyeyi kendi bilgisayarınızda **kurup çalıştıracaksınız** (yaklaşık 10 dakika).
2. Ortamları **deneyeceksiniz**: robot kolu düğmelerle kendiniz süreceksiniz (bölüm 2-5), teknenin akıntıda nasıl
   sürüklendiğini göreceksiniz (bölüm 6).
3. Yapay zeka asistanınızla **kendi simülasyon ortamınızı** kuracaksınız (bölüm 7). Örneğin motor KV'si ya da kanat
   açıklığı değişince ne olduğunu görecek, Pixhawk PID ayarını simülasyonda yapacaksınız.

---

## 1. Kurulum

Ekran kartı gerekmez. Ubuntu 22.04'te sınandı. Windows ve macOS'te de çalışması beklenir ama orada denenmedi.

### Adım 1: Python ve Git'i kurun

**Windows**
1. [python.org/downloads](https://www.python.org/downloads/) adresinden Python 3.10 ya da üstünü indirin.
   Kurulumun ilk ekranında **"Add python.exe to PATH"** kutusunu işaretleyin.
2. [git-scm.com](https://git-scm.com/download/win) adresinden Git'i kurun. Bu adım isteğe bağlıdır, Adım 2'de ZIP
   ile de indirebilirsiniz.

**Ubuntu / Debian**
```bash
sudo apt update
sudo apt install python3 python3-venv python3-pip python3-tk git
```

**macOS**
1. [python.org/downloads](https://www.python.org/downloads/) adresinden Python 3.10 ya da üstünü kurun.
2. Terminalde `git --version` yazın. Git yoksa macOS kurmayı önerir.

### Adım 2: Projeyi indirin

Git ile:
```bash
git clone https://github.com/printbora/dijital-ikiz-atolyesi
```
Git yoksa: bu sayfanın üstündeki yeşil **Code** düğmesi → **Download ZIP** → ZIP'i açın.

### Adım 3: Proje klasöründe bir terminal açın

- **Windows:** klasörü Dosya Gezgini'nde açın, adres çubuğuna `cmd` yazıp Enter'a basın.
- **Ubuntu:** klasöre sağ tıklayın → **Terminalde Aç**.
- **macOS:** Terminal'de `cd ` yazın (sonunda boşluk var), klasörü pencereye sürükleyin, Enter'a basın.

### Adım 4: Sanal ortamı ve paketleri kurun

Sanal ortam, bu projenin paketlerini bilgisayarınızdaki diğer Python işlerinden ayırır.

**Windows**
```bat
python -m venv .venv
.venv\Scripts\activate
pip install -r requirements.txt
```

**Ubuntu / macOS**
```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
```

Satırın başında `(.venv)` görünüyorsa sanal ortam etkindir. Terminali her yeniden açtığınızda yalnız ikinci satırı
(`activate`) tekrar çalıştırın.

### Adım 5: Çalıştığını görün

```bash
python ornekler/ilk_bakis.py
```

> Ubuntu ve macOS'te `python` yerine `python3` yazmanız gerekebilir. Sanal ortam etkinken genellikle ikisi de çalışır.

Beklenen çıktı:
```
küpler (gerçek konum, yalnız değerlendirme için):
  #0 red     x=+0.075 y=+0.204 z=0.072 m
  ...
kaydedildi: ilk_bakis_derinlik.png ilk_bakis_genel.png ilk_bakis_kamera.png
```

`cikti/` klasöründe sahnenin üç resmi oluşur: genel görünüm, robot kamerasının gördüğü ve derinlik görüntüsü.
Hata alırsanız sayfanın sonundaki **Sorun giderme** tablosuna bakın.

---

## 2. Robot hücresi: simülasyonu izleyin

```bash
python ornekler/izle.py
```

Bir MuJoCo penceresi açılır. Hazır denetleyici 6 küpü sırayla alıp kutularına bırakır (yaklaşık 2 dakika).

- **Sol tuşla sürükleyin:** görüntü döner. **Sağ tuşla sürükleyin:** kayar. **Tekerlek:** yakınlaşır.
- **Bir küpe çift tıklayıp Ctrl + sağ tuşla sürükleyin:** küpü itersiniz. Kol, kameranın gördüğüne göre tepki verir.

---

## 3. Robot hücresi: kolu kendiniz sürün

```bash
python ornekler/elle_kontrol.py
```

İki pencere açılır: 3B görünüm ve kumanda paneli. Panel, kolu yönetmenizi ve **sensörlerin o an ne gördüğünü**
izlemenizi sağlar.

| Ne | Düğme | Klavye (panel seçiliyken) |
|---|---|---|
| Vantuzu ileri/geri, sola/sağa götür | x+ x− y+ y− | ↑ ↓ ← → |
| Yukarı/aşağı | z▲ z▼ | PgUp / PgDn |
| Vantuzu döndür | r⟲ r⟳ | Q / E |
| Adım büyüklüğü | 1 / 5 / 10 / 25 mm | |
| Vakum aç/kapa | vakum AÇ | Boşluk |
| Bant | kaydırıcı (−120…+120 mm/s), durdur | B |
| Banda küp ekle | kırmızı / yeşil / mavi / sarı | 1 2 3 4 |
| Başlangıç konumu | eve dön | H |

**Bir küpü elle alıp kutusuna bırakın:**
1. **kırmızı** ile bir küp ekleyin. Bandı 60 mm/s'ye getirin.
2. Küp kolun önüne gelince **durdur**'a basın.
3. **banttaki en yakın küpün üstüne git** düğmesine basın. Vantuz, kameranın bulduğu küpün 20 mm üstüne gider.
4. Adımı **5**'e alıp z▼'ye üç kez basın. Sonra adımı **1**'e alıp dört kez daha basın.
5. **vakum AÇ**. Panelde "tuttu" olayı görünür.
6. Adımı **25** yapıp z▲ ile kaldırın. Küpü kırmızı kutunun üstüne götürüp vakumu kapatın. Panelde "TESLİM" yazar.

Fazla inerseniz **"EZDİ"**, küpün ortasını kaçırırsanız **"vakum tutmadı"** yazar ve nedeni gösterilir. Kolun
ulaşamayacağı bir yer isterseniz komut reddedilir ve nedeni alttaki kırmızı satırda görünür.

---

## 4. Robot hücresi: robot neyi görüyor?

![robot kamerası](belgeler/kamera.gif)

Kolu yöneten program (denetleyici) **yalnızca** şunları görür:

| Sensör | Ne verir |
|---|---|
| Derinlik kamerası, renk | 640×480 görüntü, saniyede 30 kare |
| Derinlik kamerası, derinlik | her pikselin uzaklığı (mm). Gerçek kameradaki gibi kusurlu: gölgeler, kenarlarda boşluklar, gürültü |
| Kamera kalibrasyonu | kameranın kola göre nerede durduğu |
| Kol eklemleri | dört eklemin açısı ve bunlardan hesaplanan vantuz konumu |
| Kol durumu | hareket ediyor mu, bir komut reddedildiyse nedeni |
| Vakum ve bant | verilen komutlar ve bandın hızı |

**Vakum basıncı sensörü yoktur.** Kol, küpü tutup tutmadığını ancak kameraya bakarak anlar. Simülasyon küplerin
gerçek yerini bilir; panelin "YER GERÇEĞİ" kutusu bunu gösterir. Ama bu bilgi denetleyiciye **verilmez**, yalnız
karşılaştırma içindir.

---

## 5. Robot hücresi: bir şeyi değiştirin, ne olduğunu görün

![kalibrasyon hatası deneyi](belgeler/deney_kalibrasyon.gif)

Soldaki kamera doğru yerde, sağdakinin yeri 8 mm kaymış. Kol küpün yanına iniyor ve vakum tutmuyor. Bunu kendiniz
deneyin:

```bash
python ornekler/deney.py --ayar kalibrasyon.kamera_x_mm --degerler 0 4 8 12
```

Her değer için aynı görev birkaç kez koşar ve bir tablo ile grafik çıkar (`deneyler/` klasörü). Başka denemeler:

| Komut | Ne değişir |
|---|---|
| `--ayar conveyor.tilt_deg --degerler 0 5 10` | bant yana eğik |
| `--ayar sahne.kup_surtunme --degerler 0.1 1.0` | küpler kaygan ya da tutucu |
| `--ayar arm.cmd_latency --degerler 0.03 0.6` | kol komutlara geç tepki verir |
| `--ayar camera.depth_noise_at_1m --degerler 0.002 0.03` | kamera daha gürültülü |
| `--ayar denetleyici.BELT_SPEED --degerler 0.03 0.12` | bant daha hızlı |
| `--hazir` | 12 hazır deneyin hepsi (yaklaşık 45 dakika) |

Hazır deneylerin sonuçları ve yorumları: [`deneyler/OZET.md`](deneyler/OZET.md)

---

<a id="tekne-ikizi"></a>

## 6. Tekne: akıntıda rota takibi

> 🙏 Bu örneği **Gürsel** ([@gurselturkeri](https://github.com/gurselturkeri)) hazırladı ve depoya katkı olarak gönderdi. Rehberi izleyerek sıfırdan bir ikiz kurmanın,
> sonuçlarını dürüstçe doğrulamanın ve sınırlarını açıkça yazmanın çok güzel bir örneği oldu. Katkısı için çok
> teşekkür ederiz!

Atölyenin ikinci ortamı, rehberi izleyerek kurulmuş bir öğrenci katkısı: iki döner motorlu bir **WAM-V** insansız su üstü aracı, GPS ve IMU ile iki
noktalı bir rotayı izliyor. Robot hücresindeki katman yapısının (parametreler → fizik → aktüatör → sensör →
arayüz → denetleyici → deney → doğrulama) başka bir sisteme nasıl taşındığını gösteriyor. Kendi projenize
başlarken iyi bir kalıptır.

![tekne ikizi: akıntısız ve akıntılı koşu](belgeler/tekne.gif)

Solda akıntı yok: tekne rotayı izliyor ve hedefe 2 cm yaklaşıyor. Sağda 0,25 m/s akıntı var: tekne yana
sürükleniyor ve süre dolduğunda hedefe 0,65 m uzakta kalıyor.

- **Fizik:** yatay düzlemde 3 serbestlik derecesi (ileri, yana, dönüş), ek kütle, doğrusal ve karesel sönüm,
  sabit akıntı. MuJoCo gerekmez, yalnız Python ve NumPy.
- **Denetleyici:** PID ve ileri besleme, iki motora itki dağıtımı. Denetleyici yalnız GPS ve IMU ölçümünü görür.
- **Doğrulama:** sonuçlar ayrıntılı tekne simülatörü VRX'in kayıtlarıyla karşılaştırılıyor. İleri hareket
  %3-6, dönüş %15 farkla tutuyor.

Komutlar, Adım 4'teki sanal ortam etkinken depo klasöründen çalıştırılır:

```bash
python -m tekne.deney --gorev                                                   # rotayı bir kez koş (1 saniyeden kısa)
python -m tekne.deney --ayar env.current_speed --degerler 0 0.05 0.1 0.25 0.5   # akıntıyı tara -> cikti/tekne/
python -m tekne.deney --ayar vessel.mass --degerler 180 250 350 500             # tekne ağırlaşırsa ne olur?
python -m tekne.dogrulama                                                       # VRX ile karşılaştırma tablosu
python -m pytest -q tekne/tests                                                 # 35 test
```

Taranabilecek diğer ayarlar: `sensors.gps_pos_sigma` (GPS gürültüsü), `thrusters.max_thrust` (motor gücü). Sonuçlar
ve modelin sınırları: [`tekne/README.md`](tekne/README.md). Akıntıda neden başarısız olduğu da orada:
denetleyicinin akıntıyı karşılayan bir ileri beslemesi yok. Bunu eklemek iyi bir alıştırma.

---

<a id="kendi-ortaminiz"></a>

## 7. Kendi simülasyon ortamınızı kurun

Bu depo yapay zeka asistanlarının okuması için yazılmış iki rehber içerir:

- [`IKIZ_REHBERI.md`](IKIZ_REHBERI.md): dijital ikizin katmanları, tasarım kararları ve gerçek sistemle ikiz
  arasındaki farktan çıkan dersler.
- [`FIZIK_UYARLAMA.md`](FIZIK_UYARLAMA.md): fizik motorunu uçağa, drone'a, kara aracına ya da kendi STL
  dosyalarınıza uyarlama, hangi programların kurulacağı ve hazır tarifler (motor KV'si, kanat açıklığı ve havada
  kalma süresi, Pixhawk PID ayarı, kara aracı).

Claude, ChatGPT, Copilot, Cursor gibi bir asistana bu depoyu verin ve şunu yazın. Köşeli parantezleri kendi
bilgilerinizle doldurun:

> Bu depodaki `IKIZ_REHBERI.md` ve `FIZIK_UYARLAMA.md` dosyalarını baştan sona oku. Kendi simülasyonumu nasıl
> yapacağımı öğrenmek istiyorum. Sistemim: **[ör. 4 rotorlu drone / sabit kanatlı model uçak / tekerlekli robot]**.
> Simülasyonda görmek istediklerim: **[ör. motor KV'sini değiştirince uçuş süresi ve akım nasıl değişir · kanat
> açıklığını değiştirince ne kadar havada kalır · Pixhawk PID ayarlarını simülasyonda nasıl yaparım]**.
> Elimdeki veriler: **[ör. STL dosyaları, tartılmış ağırlık, motor/pervane/batarya bilgisi, uçuş kaydı]**.
> Bilgisayarım: **[Windows / Ubuntu / macOS]**. Önce bana eksik bilgiler için sorular sor, sonra bir plan yaz,
> sonra çalışan en basit simülasyonu kur ve istediğim parametreyi tarayıp sonucu tabloyla göster.

STL dosyalarınız varsa önce şunu çalıştırın. Dosyanın birimini, boyutlarını, ağırlık merkezini ve ataletini
gösterir:
```bash
python araclar/stl_incele.py parcam.stl --birim mm --kutle 0.35
```

> **Not:** Bu yöntem **basit** dijital ikizler içindir: hızlı kurulur, her şeyi görülebilir, sonuçları yaklaşıktır.
> Daha gerçekçi sonuç gerektiğinde aynı yapı **JSBSim** (uçuş dinamiği), **FlightGear** (uçuş görüntüsü ve arazi),
> **Gazebo** (robot ve sensör simülasyonu) ya da **PX4/ArduPilot SITL** (gerçek otopilot yazılımı) ile kurulabilir.
> Asistanınız bunu size `FIZIK_UYARLAMA.md` üzerinden anlatacaktır.

**Ortamınızı atölyeye ekleyin:** çalışan bir ortam kurduysanız GitHub'da depoyu çatallayıp (fork) bir pull request
gönderin. Tekne ortamı da böyle bir katkıyla atölyeye girdi.

---

## Sorun giderme

| Hata | Çözüm |
|---|---|
| `python` ya da `pip` bulunamadı | Windows: Python'u yeniden kurup "Add to PATH" kutusunu işaretleyin. Ubuntu/macOS: `python3` ve `pip3` yazın |
| `No module named 'mujoco'` | sanal ortam etkin değil: Adım 4'teki `activate` satırını çalıştırın |
| Windows: `activate` çalışmıyor, "running scripts is disabled" | PowerShell'de bir kez `Set-ExecutionPolicy -Scope CurrentUser RemoteSigned` çalıştırın ya da `cmd` kullanın |
| `No module named 'tkinter'` (elle kontrol) | Ubuntu: `sudo apt install python3-tk`. Windows/macOS: Python'u python.org'dan kurun |
| Linux: `Failed to make the EGL context current` / `EGL` hatası | ekran kartı sürücüsü yoksa: `sudo apt install libosmesa6` ve komutun başına `MUJOCO_GL=osmesa` ekleyin |
| macOS: pencere açılmıyor, `mjpython` isteniyor | pencereli örneklerde `python` yerine `mjpython` yazın (MuJoCo ile gelir) |
| ROS kurulu terminalde testler `No module named 'yaml'` veriyor | `env -u PYTHONPATH python3 -m pytest -q tests/` |
| Pencere çok yavaş | başka ağır programları kapatın; simülasyon gerçek zamana yetişemezse kendini yavaşlatır |

Testleri çalıştırmak için: `python -m pytest -q tests tekne/tests` (45 test geçmeli, 1 tanesi atlanır).

---

<details>
<summary><b>Klasörler ve dosyalar</b></summary>

| Klasör | İçerik |
|---|---|
| `tekne/` | **Tekne ortamı:** WAM-V teknesinin ikizi (model, denetleyici, parametre taraması, testler) |
| `dobot_twin/` | **Robot hücresi ortamı.** `params.py` (bütün sayılar tek yerde) · `scene.py` (parametrelerden MuJoCo sahnesi) · `kinematics.py` (kol geometrisi) · `sim.py` (zaman adımı, kol hareketi, vakum, bant, kamera kusurları, olay kaydı) |
| `cell/` | **Ortak arayüz.** `api.py`: denetleyicinin konuştuğu tek arayüz. `ros_cell.py`: aynı arayüzün gerçek hücre (ROS 2) karşılığı. `controller_baseline.py`: basit, geliştirilmeye açık denetleyici |
| `ornekler/` | `ilk_bakis.py`, `izle.py`, `elle_kontrol.py`, `bolum_video.py`, `deney.py` |
| `deneyler/` | Hazır deneylerin sonuçları (tablo + grafik + ham veri) |
| `araclar/` | `stl_incele.py`: STL birimi, kapalılığı, ağırlık merkezi, atalet, MuJoCo parçası |
| `canli/` | **Canlı ikiz:** gerçek kameradan küpleri bulup RViz'de gösteren ROS 2 düğümü. Donanımsız deneme: `python canli/kayittan_dene.py` |
| `ros/` | İkizin ROS 2 yüzü: gerçek sürücülerle aynı topic ve servisler |
| `tests/` | Kinematik, kavrama, bant, kamera testleri |
| `belgeler/` | README görselleri; `gif_uret.py` robot hücresi GIF'lerini, `tekne_gif.py` tekne GIF'ini yeniden üretir |
| `assets/meshes/` | Kol meshleri ([magician_ros2](https://github.com/jkaniuka/magician_ros2) projesinden, MIT) |

</details>

## Teşekkür

- **Gürsel** ([@gurselturkeri](https://github.com/gurselturkeri)): tekne (WAM-V) ikizi örneği, `tekne/` klasörü.

Siz de kendi ortamınızı atölyeye ekleyebilirsiniz (bölüm 7).

## Lisans

Kod ve belgeler kamu malıdır ([The Unlicense](https://unlicense.org)): izin istemeden, isim vermeden, her amaçla
kullanabilir, değiştirebilir, dağıtabilirsiniz. Tek istisna `assets/meshes/` altındaki kol meshleridir:
[magician_ros2](https://github.com/jkaniuka/magician_ros2) projesinden türetildiler ve onun MIT lisansı altında
kalırlar (`assets/meshes/LICENSE-magician_ros2`).
