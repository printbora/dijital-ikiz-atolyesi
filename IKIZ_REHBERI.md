# Dijital İkiz Rehberi

> **Bu dosya bir yapay zeka asistanının okuması için yazıldı.** Bir öğrenci sana bu depoyu verip "kendi sistemim
> için dijital ikiz kur" dediğinde buradaki yöntemi izle. Bu depo (Dijital İkiz Atölyesi) çalışan simülasyon
> ortamları içerir: robot hücresi (kol + konveyör + derinlik kamerası) ve tekne. Bunlar **örnektir**. Görevin bu ortamları kopyalamak değil, **katman yapısını, kararların gerekçelerini ve
> doğrulama disiplinini** öğrencinin sistemine taşımak.
>
> İnsan okuyucu: [README.md](README.md) kurulumu anlatır. Bu dosya "nasıl ve neden" sorularını yanıtlar.

---

## 0. Asistana çalışma kuralları

0. **Kapsamı söyle.** Bu yöntem **basit** dijital ikizler içindir. Sonuçlar yaklaşıktır. Daha doğru veri için
   aynı katman yapısı JSBSim, FlightGear, Gazebo, PX4/ArduPilot SITL gibi araçlara taşınabilir. Bunu öğrenciye ilk
   konuşmada açıkça anlat (ayrıntı: `FIZIK_UYARLAMA.md`, "Önce öğrenciye söyle" bölümü).
1. **Önce sor, sonra kur.** Kod yazmadan önce öğrenciden şunları öğren (Bölüm 6, Adım 1):
   - Sistem ne? (uçak, drone, araç, kol, hat, bina, batarya…)
   - İkiz **hangi soruyu** cevaplayacak? "Her şeyi simüle et" bir soru değil. "CG 3 cm kayarsa irtifa tutma
     bozulur mu?" bir sorudur. Soru, neyin modelleneceğini ve neyin dışarıda kalacağını belirler.
   - Elde hangi **ölçümler** var? Datasheet, CAD, tartı, uçuş/sürüş kaydı, kamera kaydı.
   - Gerçek sistemle **bağlantı** olacak mı (canlı ikiz), yoksa yalnız çevrimdışı simülasyon mu?
   - Hangi bilgisayar ve işletim sistemi var? GPU var mı? ROS kullanılıyor mu?
2. **En basit çalışan ikizle başla**, sonra katman katman ekle. İlk sürüm bir saatte çalışmalı.
3. **Her sayı tek bir parametre dosyasında** dursun, birimiyle ve kaynağıyla birlikte. Ölçülmemiş, tahmin edilmiş
   değerleri açıkça işaretle (bu depoda `# MEASURE`). Öğrenciye hangi sayıların tahmin olduğunu listele.
4. **Uydurma.** Bir katsayıyı bilmiyorsan kaynağını sor ya da makul aralığı ver ve "tahmin" diye işaretle.
   Uydurulmuş bir sayı ikizi sessizce yanlış yapar, bu da hiç ikiz olmamasından kötüdür.
5. **Belirlenimci (deterministik) ol.** Aynı tohum (seed) ve aynı parametreler aynı sonucu vermeli. Yoksa bir
   değişikliğin etkisini gürültüden ayıramazsın.
6. **Denetleyici yer gerçeğini (ground truth) göremez.** Yalnız sensörleri görür. Yer gerçeği yalnız
   değerlendirme içindir.
7. **İkizin başarısı gerçek başarının kanıtı değildir.** Bölüm 5'teki dersleri öğrenciye anlat ve doğrulama
   adımını (Bölüm 6, Adım 10) asla atlama.
8. Öğrenciye her adımda **çalıştırılabilir bir komut** ve beklenen çıktıyı ver.

---

## 1. Bu depodaki ikiz ne yapıyor?

Gerçek bir hücre: masada bir **Dobot Magician** (4 eksenli, step motorlu, ucunda vakumlu tutucu), yanında bir
**konveyör bant**, yukarıda eğik duran bir **Intel RealSense D435** renk + derinlik kamerası. Bant üzerinde 25 mm'lik
renkli küpler geliyor. Kol kameradan küpü buluyor, vakumla alıyor ve rengine göre dört kutudan birine bırakıyor.

İkiz bu hücrenin **MuJoCo** fizik motorundaki karşılığı:

```
           ┌──────────── parametreler (params.py) ────────────┐
           ▼                                                   ▼
   sahne (scene.py) ──► fizik (MuJoCo) ◄── aktüatör modeli (sim.py: kol, vakum, bant)
                             │
                             ├──► sensör modeli (sim.py: D435 renk + derinlik + kusurlar)
                             └──► olaylar / değerlendirme (teslim, ezildi, düştü…)
                                        ▲
   denetleyici ◄──► ortak arayüz (cell/api.py) ◄──► SimCell (ikiz)  |  RosCell (gerçek hücre, ROS 2)
                                        │
                      deney ortamı (ornekler/deney.py)   canlı ikiz (canli/ikiz_rviz.py)
```

**İkinci çalışan örnek: `tekne/`.** Bu rehber izlenerek kurulmuş bir WAM-V su üstü aracı ikizi: `SORU.md`,
`params.py` (ölçülmemiş değerler `# MEASURE` ile işaretli), `sim.py`, `arayuz.py`, `denetleyici.py`, `deney.py`,
`dogrulama.py` (VRX simülatörüyle sayısal karşılaştırma) ve testler. Öğrencinin sistemi bir araç ya da hava aracıysa
yapı olarak önce bu örneğe bak: MuJoCo gerektirmeyen, saf Python bir ikizin nasıl kurulduğunu gösterir.

Çalıştırma: `README.md` → Hızlı başlangıç. Kodu okumaya buradan başla: `dobot_twin/params.py` (sayılar),
`dobot_twin/sim.py` (davranış), `cell/api.py` (arayüz), `cell/controller_baseline.py` (örnek denetleyici).

---

## 2. Bir dijital ikizin katmanları

Her ikiz, alanı ne olursa olsun, aşağıdaki katmanlardan oluşur. Tablo, katmanın bu depodaki karşılığını ve bir
**sabit kanatlı uçak** ikizindeki karşılığını yan yana gösteriyor.

| # | Katman | Bu depoda | Dosya | Uçak ikizinde |
|---|---|---|---|---|
| 1 | **Parametreler** | kol uzunlukları, eklem sınırları, hız/ivme, bant ölçüleri, kamera iç parametreleri, küp kütlesi | `dobot_twin/params.py` | kütle, atalet tensörü, CG, kanat alanı/açıklığı/kordu, aerodinamik katsayılar, motor itki eğrisi |
| 2 | **Geometri / sahne** | MJCF metni parametreden üretilir. Meshler yalnız görüntü için, çarpışma için basit şekiller kullanılır | `dobot_twin/scene.py` | gövde, kanat ve kuyruk geometrisi (görüntü), iniş takımı temas noktaları |
| 3 | **Fizik motoru** | MuJoCo: temas, sürtünme, serbest cisimler (küpler), kısıtlar (vakum) | `sim.py` → `mujoco.mj_step` | 6 serbestlik dereceli katı cisim + aerodinamik kuvvetler (JSBSim veya kendi RK4 entegratörün) |
| 4 | **Aktüatör modeli** | kol: yamuk hız profili, komut gecikmesi, eklem sınırları, sürücünün doğrulama kuralları (birebir) · vakum: sızdırmazlık penceresi · bant: ivme sınırlı hız | `sim.py` (`ptp`, `_start_next`, `_suction_physics`) | servo hız sınırı, gecikme, ölü bölge, sapma sınırı · motor/pervane dinamiği |
| 5 | **Sensör modeli** | D435: gerçek iç parametreler, stereo gölge, kenar delikleri, uçan pikseller, z² ile büyüyen gürültü, renk tepkisi | `sim.py` (`camera`, `d435_depth_artifacts`) | IMU (gürültü + sapma kayması), GNSS (5-10 Hz, gecikme), pitot (hava hızı), barometre |
| 6 | **Görev ve değerlendirme** | olaylar: `delivered`, `wrong_bin`, `crushed`, `dropped`, `fell_off_belt`, `knocked`, `no_seal`, `alarm` | `sim.py` (`Event`, `_bookkeeping`) | `stall`, `overspeed`, `ground_strike`, `geofence`, irtifa hatası RMS, yük faktörü aşımı |
| 7 | **Ortak arayüz** | `Cell`: `frame()`, `move()`, `suction()`, `conveyor()`. İkiz ve gerçek hücre aynı arayüzü uygular | `cell/api.py`, `cell/ros_cell.py` | otopilot arayüzü: MAVLink / ROS topic'leri. İkiz ile gerçek uçak aynı mesajları konuşur (SITL) |
| 8 | **Deney ortamı** | tek parametreyi değiştir, N tohum koş, tablo + grafik | `ornekler/deney.py` | CG, rüzgâr, gecikme, sensör sapması taramaları |
| 9 | **Canlı ikiz** | gerçek kameradan küpleri bul, RViz'de kol + bant + küpler | `canli/ikiz_rviz.py` | telemetriden durum kestirimi + 3B görünüm, gerçek ile ikizin tahmini arasındaki fark |

**Katman sırası önemlidir.** Parametreler her şeyi besler. Sahne yalnız parametreden üretilir, elle sayı girilmez.
Denetleyici yalnız 7. katmanı görür, yani ikizin içini bilmez. Bu sayede aynı denetleyici gerçek sistemde değişmeden
çalışır.

---

## 3. Bu ikizdeki tasarım kararları ve gerekçeleri

Her karar bir **soruya göre** verildi. Sen de kendi ikizinde her kararın gerekçesini yaz.

| Karar | Neden | Ders |
|---|---|---|
| Kol fizikle **değil**, kinematikle sürülür (her adımda eklem açıları atanır) | Gerçek kol step motorlu ve konum kontrollü: yük ne olursa olsun planlanan yolu izler. Tork/dinamik modellemek bilgi eklemez, hata ekler | Gerçek sistem neyi "garanti" ediyorsa onu fizikle değil kuralla modelle |
| Kinematik ve sürücü doğrulama kuralları gerçek sürücüyle **birebir** (testte 500+ rastgele pozda karşılaştırılır) | Denetleyicinin ikizde kabul edilen bir hareketi gerçekte reddedilmemeli | Arayüzün kenarını (neyin reddedildiğini) birebir kopyala |
| Vakum = MuJoCo **weld kısıtı** + sızdırmazlık penceresi (vantuz küp yüzünün ortasında, en çok ~5,5 mm kaçık, küp düz) | Gerçek vakumun akışkanlar dinamiği soruyla ilgisiz. İlgili olan "ne zaman tutar, ne zaman tutmaz" | Karmaşık bir olayı **eşik davranışıyla** modellemek çoğu zaman yeterli |
| Bant = hızı her adımda atanan kayar gövde. Küpleri **sürtünme** taşır | Küpler banttan kayabilmeli, eğik bantta yana gidebilmeli | Taşıma "teleport" değil fizik olursa beklenmedik durumlar da ortaya çıkar |
| D435 kusurları (gölge, delik, uçan piksel) **açıkça** modellendi | Kusursuz derinlikle yazılan algılama gerçek kamerada çöker | Sensörün **en kötü** davranışını modelle, ortalamasını değil |
| Kamera "nominal" (denetleyicinin bildiği) ve "gerçek" konum diye ikiye ayrılır (`perturb_camera`) | Kalibrasyon hatasının etkisini ölçebilmek için | Kalibrasyonu olan her sensörde bu ayrımı yap |
| Senaryo rastgeleliği (küp sırası, konumu) ile sensör gürültüsü **ayrı** rastgele akışlardan gelir | Kamera daha sık okununca senaryo değişmemeli | Rastgele akışları amaca göre ayır |
| Olaylar (`Event`) ayrıntılı ve **nedenli** kaydedilir ("vantuz merkezden 7,1 mm kaçık") | "Başarısız" demek yetmez, neden başarısız olduğunu bilmek gerekir | Değerlendirmeyi bir sayıya değil, **olay günlüğüne** dayandır |
| `params.py` içinde `TwinParams()` (datasheet varsayılanları) ve `TwinParams.fablab()` (gerçek hücrenin ölçülmüş hali) ayrı | Hangi sayı ölçüldü, hangisi varsayıldı, her zaman görülsün | Ölçülmüş ile varsayılanı karıştırma |

---

## 4. Neyi değiştirirsen ne olur? (deney sonuçları)

Deneyler `python3 ornekler/deney.py --hazir` komutuyla üretildi (12 hazır deney, `deneyler/hazir.json`,
~45 dk). Her değer 5 farklı senaryo × 6 küp × 80 s simülasyon zamanı, yani 30 küp. 1-2 küplük (%3-7) fark
gürültü düzeyindedir. Ayrıntılı tablolar, grafikler ve her deneyin yorumu [`deneyler/OZET.md`](deneyler/OZET.md)
dosyasında.

<!-- OZET_TABLO -->
| Değiştirilen | Değerler → teslim % | Baskın kayıp (en kötü değerde) | Ders |
|---|---|---|---|
| `kalibrasyon.kamera_x_mm` | 0→100 · 2→97 · 4→93 · 6→97 · 8→13 · 12→0 | vakum tutmadı 50 | uçurum: eşiğe kadar belirti yok |
| `kalibrasyon.kamera_z_mm` | 0→100 · 3→97 · 6→0 · 10→0 · 15→0 | banttan düşen 18 | sessiz körlük: hata kolda değil algı eşiğinde |
| `kalibrasyon.kamera_yaw_deg` | 0→100 · 0.5→97 · 1→97 · 2→83 · 3→0 | vakum tutmadı 50 | açı hatası uzaklıkla büyür |
| `camera.depth_noise_at_1m` | 0.002→100 · 0.01→97 · 0.03→33 · 0.06→0 | banttan düşen 18 | gürültü önce algıyı bozar |
| `denetleyici.BELT_SPEED` | 0.03→97 · 0.06→100 · 0.09→97 · 0.12→93 | düşürülen 2 | karar: hız kazancı, başarı kaybı yok |
| `arm.cmd_latency` | 0.03→100 · 0.1→97 · 0.3→93 · 0.6→100 | ezilen 1, düşürülen 1 | dayanıklılık denetleyicinin tasarımından gelir |
| `arm.joint_vel_dps` | 50→97 · 100→100 · 200→100 · 320→100 | düşürülen 1 | yalnız süre değişir |
| `sahne.kup_surtunme` | 0.02→100 · 0.05→100 · 0.1→97 · 0.3→100 · 1→100 | — | 'dur ve yeniden ölç' fizik belirsizliğini sönümler |
| `conveyor.tilt_deg` | 0→100 · 3→97 · 6→100 · 10→93 | düşürülen 2 | eşik fizikten hesaplanabilir: tan(eğim) < μ |
| `arm.suction_radius` | 0.006→97 · 0.008→93 · 0.01→100 · 0.012→97 | düşürülen 1 | pay, hata gelene kadar görünmez |
| `parts.mass` | 0.005→97 · 0.01→100 · 0.05→97 · 0.2→100 | yanlış kutu 1 | modellenmeyen etki görünmez |
| `timestep` | 0.001→93 · 0.002→100 · 0.004→97 · 0.008→100 | düşürülen 2 | bu modelde 1-8 ms güvenli |
<!-- /OZET_TABLO -->

**Bu tablodan çıkan genel dersler** (her alana taşınır):

1. **Uçurum etkileri vardır.** Birçok parametrede performans önce hiç değişmez, sonra bir eşikte birden çöker:
   kamera kalibrasyon hatası 6 mm'de %97, 8 mm'de %13; açı hatası 1°'de %97, 3°'de 0. Tek bir noktada deneyip
   "sağlam" deme. **Tara.**
2. **Hata gördüğün yerde olmayabilir.** Kamera 6 mm yukarı kayınca kol hiçbir küpü denemedi bile, hepsi banttan
   düştü. Sorun kolda değil, algının yükseklik eşiğindeydi: küpler görünmez oldu. Kayıp türüne bak ("vakum
   tutmadı" mı, "banttan düştü" mü?). Tür, arızanın hangi katmanda olduğunu söyler.
3. **Denetleyicinin tasarımı dayanıklılık getirir.** Sürtünmeyi 0,02'ye indirince küp bant durduktan sonra 9 mm
   kaydı. Komut gecikmesini 20 katına çıkarınca kol geç tepki verdi. İkisinde de teslim düşmedi, çünkü denetleyici
   bandı durdurup küpün yerini **yeniden ölçüyor**. Aynı deneyler hareketli banttan alan bir denetleyicide çok farklı
   çıkardı. Bir parametrenin "önemsiz" çıkması, o denetleyici için geçerlidir.
4. **Modelin modellemediği şey sonucu değiştirmez.** Vakum ideal bir kaynak (weld kısıtı) olarak modellendi, kuvvet
   sınırı yok. Küp kütlesini 40 kat artırmak hiçbir şeyi değiştirmedi. Bu ikiz "vakum ağır küpü tutar mı?"
   sorusuna **cevap veremez**. Etki görmüyorsan önce modelin o etkiyi içerip içermediğine bak.
5. **Motorun kurallarını bil.** Sürtünme deneyinin ilk sürümünde yalnız küpün sürtünmesi değiştirildi ve hiçbir
   etki çıkmadı. MuJoCo, temas eden iki yüzeyin sürtünmesinden **büyüğünü** kullanır; bant 0,9'da kalmıştı. Bir
   parametreyi değiştirdiğinde, fizik motorunun onu gerçekten kullandığını küçük bir ölçümle doğrula (burada: küpün
   bant durduktan sonra ne kadar kaydığı).
6. **Değerlendirme kodu da yanılabilir.** İlk koşuda kusursuz ayarlarda bile her 18 küpten 2-3'ü "ezildi"
   sayılıyordu ve bu sayı hangi parametre değişirse değişsin sabit kalıyordu. Olay, vantuz küpü bıraktığı anda
   yanlışlıkla kaydediliyordu (düzeltildi: `sim.py`, `_released_t`). Bütün ayarlarda değişmeyen bir hata sayısı
   görürsen önce ölçüm aracından şüphelen.
7. **Paylar etkileşir.** Vantuz yarıçapı tek başına önemsiz çıktı (6-12 mm), çünkü kalibrasyon doğruyken vantuz
   küpün ortasına iniyor. Ama yarıçap büyüdükçe sızdırmazlık payı 9,5 mm'den 3,5 mm'ye daralıyor ve kalibrasyon
   hatasına karşı dayanıklılık azalıyor. Tek tek zararsız iki parametre birlikte zararlı olabilir: önemli
   çiftleri birlikte tara.
8. **Zaman adımı bir fizik parametresidir.** Bu modelde 1-8 ms arası sonuç değişmedi, yani 2 ms güvenli. Her yeni
   ikizde bu deneyi yap. Sonuç zaman adımına bağlıysa adım çok büyüktür (uçakta ve drone'da hızlı dinamikler
   daha küçük adım ister).

---

## 5. Gerçek ile ikiz arasındaki fark: sahadan dersler

Bu ikiz gerçek hücrede defalarca sınandı. İkizde başarılı olan bazı denetleyiciler gerçekte başarısız oldu.
Nedenleri, her alanda karşına çıkacak türden:

| İkizde | Gerçekte | Ders |
|---|---|---|
| Masa-kol yükseklik ilişkisi datasheet'ten alındı | Kolla banda dokunarak ölçüldü: varsayım **~10 mm yanlıştı** | "Bilinen" sayıları da ölç. Temasla, yani doğrudan ölçmek en güvenilir yöntem |
| Vakum küp yüzeyinin 4 mm üstündeyken de tutuyor | Gerçek vantuz **temas** istiyor: 12 mm üstte kaldı, tutmadı | Eşik modellerini gerçek ölçümle ayarla, cömert bırakma |
| Bant düz bir düzlem | Bant bir uçtan öbür uca **~4 mm alçalıyor**, yer yer 3 mm dalgalı | "Düz", "dik", "simetrik" varsayımlarını ölç |
| Kalibrasyon işareti düz bir plaka, kolda hata yok | Gerçek işaretin derinlik ölçümündeki 3B gürültü **2,3-5,2 mm**, kalibrasyon kabul eşiği 2,0 mm. İkiz geçti, gerçek geçmedi | Sensör gürültüsünü ikize **gerçek kayıttan** ölçerek koy |
| Kamera karesi anında geliyor | Kare gecikmesi **~230 ms** | Gecikmeleri ölç ve modelle (bkz. `arm.cmd_latency` deneyi) |
| Kamera renkleri temiz | Sarı küp soluk görünüyor, bantın rayı maviyle karışıyor, siyah bantın derinliği ~5 mm sapıyor | Renk ve malzeme tepkisini gerçek kareden ayarla (`color_mix`) |
| Sahnede yalnız kol, bant ve küpler var | Vakum hortumu kamerada "hayalet küp" olarak algılandı | Gerçek dünyada modelde olmayan nesneler vardır. Algılamayı gerçek karelerle sına (`canli/kayittan_dene.py`) |
| Kalibrasyon bir kez yapıldı | Kamera ve bant haftalar içinde oynadı, eski kalibrasyon geçersiz kaldı | Kalibrasyon **eskir**. Ne zaman ve neye göre ölçüldüğünü kaydet, gerektiğinde tekrarla |
| Eklem açıları her zaman doğru | Kol açılışta taban eklemini sahte bir sıfırda başlatıyor (artımlı enkoder). Önce "homing" gerekiyor | Başlatma ve durum belirsizliğini modelle ya da prosedürle kapat |
| Kamera yukarıdan bakıyor | Kamera sahada 41° eğik takıldı. Üstten bakış için ayarlanmış denetleyicinin ikizdeki puanı, ikizin kamerası da eğik konuma alınınca 0,38'den 0,04'e düştü | Sensör yerleşimi değişince ikizi de güncelle ve **yeniden sına** |

**Kural:** İkizden gerçek sisteme geçmeden önce, ikizin parametrelerini gerçek kayıtla karşılaştır. Aynı girdiye
ikiz ve gerçek sistem aynı çıktıyı veriyor mu? Fark hangi büyüklükte? Bu farkı ölçmediğin sürece ikizdeki başarı
yalnızca bir **umut**tur.

---

## 6. Kendi sistemine uyarlama: adım adım tarif

### Adım 1: Soruyu ve sınırları yaz
`SORU.md` adlı bir dosya oluştur:
- Cevaplanacak soru(lar) ve başarı ölçütü (sayı olarak).
- Zaman ölçekleri: en hızlı önemli olay ne kadar sürer? (kol: ~10 ms temas · uçak: kısa periyot modu ~1 s, servo
  ~20 ms · araç: lastik ~5 ms). Zaman adımı en hızlı olaydan **en az 10 kat** küçük olmalı.
- Modelin **dışında** kalanlar ve nedenleri (ör. "aeroelastisite yok, kanat rijit").

### Adım 2: Fizik motorunu seç

Ayrıntılı tarif (uçak, drone, kendi STL'lerin, kurulacak kütüphaneler): [`FIZIK_UYARLAMA.md`](FIZIK_UYARLAMA.md).

| Sistem | Önerilen motor / araç | Neden |
|---|---|---|
| Robot kol, tutma, temas, manipülasyon | **MuJoCo** (bu depo), PyBullet, Drake, Isaac Sim | temas ve sürtünme kararlı, hızlı, Python'dan kolay |
| Sabit kanatlı uçak | **JSBSim** (`pip install jsbsim`, XML uçak tanımı, aero tabloları, atmosfer modeli), ArduPilot SITL / PX4 SITL (otopilot dahil) | uçuş dinamiği için endüstri standardı, gerçek otopilotla aynı arayüz |
| Çok rotorlu drone | PX4 SITL + Gazebo, ArduPilot SITL, ya da kendi 6-SD + RK4 modelin (numpy) | rotor itkisi ve sürüklemesi basit, otopilot SITL gerçek yazılımı koşar |
| Kara aracı | kinematik/dinamik bisiklet modeli (numpy), CARLA, Project Chrono (arazi, süspansiyon) | soruya göre: rota takibi için bisiklet modeli yeter, arazi için Chrono |
| Mobil robot, depo robotu | Gazebo, Webots, Isaac Sim | ROS entegrasyonu, hazır sensörler |
| Su altı / deniz aracı | Stonefish, Gazebo + hidrodinamik eklentiler | kaldırma kuvveti, sürükleme, akıntı |
| Akış, ısı, yapı | OpenFOAM, FEniCS, CalculiX → **indirgenmiş model** (tablo/regresyon) | gerçek zamanlı ikiz için ağır, çevrimdışı hesapla tabloya dök |
| Batarya, elektrik | eşdeğer devre modeli (numpy), PyBaMM | soruya göre basit RC modeli çoğu zaman yeter |
| Üretim hattı, lojistik (ayrık olaylar) | SimPy | fizik yok, kuyruk ve zaman var |

**Seçim kuralı:** Sorunu çözen **en basit** motoru seç. Bir uçağın irtifa tutmasını sorgulamak için foton gerçekçi
render gerekmez. Bir kolun küp tutması için CFD gerekmez. Motoru, gerçek sistemin yazılımıyla aynı arayüzü
konuşabiliyorsa (SITL, ROS) ayrıca tercih et.

### Adım 3: Parametre dosyası
`params.py` dosyasının yapısını kopyala: alt sistem başına bir `dataclass`, her alanın yanında birim ve kaynak,
tahminler `# MEASURE` ile işaretli. Datasheet varsayılanları ile ölçülmüş değerler için ayrı kurucular
(`TwinParams()` ve `TwinParams.fablab()` gibi).

### Adım 4: Sahne / model
Model dosyası (MJCF, JSBSim XML, URDF, SDF) **elle değil, parametreden üretilsin** (`scene.py` örneği). Böylece
bir parametre değişince model de değişir ve deney ortamı çalışır.

### Adım 5: Aktüatör modeli
Gerçek aktüatörün komut arayüzünü **birebir** kopyala: hangi komutları kabul ediyor, hangilerini reddediyor,
gecikmesi, hız/ivme sınırı, ölü bölgesi. Gerçek sistem neyi garanti ediyorsa (step motor konumu, servo açısı)
kuralla modelle. Fizikten çıkanı (kayma, temas, aerodinamik yük) fizikle modelle.

### Adım 6: Sensör modeli
Her sensör için: örnekleme hızı, gecikme, gürültü (ve büyüklüğe bağımlılığı), sapma (bias) ve kayması, veri yokluğu
durumları, koordinat çerçevesi. Bu sayıları **gerçek kayıttan** al. Datasheet çoğu zaman iyimserdir.

### Adım 7: Görev ve olaylar
Başarı ve başarısızlık türlerini **adlandır** ve olay günlüğüne nedeniyle yaz (`Event` örneği). Yer gerçeği yalnız
burada kullanılır.

### Adım 8: Ortak arayüz
Denetleyici/otopilot ile ikiz arasına ince bir arayüz koy (`cell/api.py`). Aynı arayüzün gerçek sistem karşılığını da
yaz (`cell/ros_cell.py`). Sonuç: ikizde sınanan kod gerçek sistemde **değişmeden** koşar. Uçakta bu genellikle
SITL'dir: gerçek otopilot yazılımı, sensörlerini ikizden okur.

### Adım 9: Deney ortamı
`ornekler/deney.py` yapısını kopyala: `--ayar yol.alan --degerler ...` ile tek bir şeyi değiştir, N tohumla koş,
olayları say, tablo ve grafik üret. Önce Bölüm 4'teki türden bir **hassasiyet haritası** çıkar: hangi parametre
önemli, hangisi değil? Ölçüm emeğini önemli olanlara harca.

### Adım 10: Doğrulama (atlanmaz)
- **Birim testleri:** kinematik/dinamik denklemler bilinen değerleri veriyor mu? (`tests/test_twin.py`)
- **Fiziksel akıl testleri:** serbest düşüş g ile mi? Enerji korunuyor mu? Zaman adımını yarıya indirince sonuç
  değişiyor mu?
- **Gerçek kayıtla karşılaştırma:** aynı girdi → ikiz ve gerçek çıktı yan yana. Farkı sayıyla raporla.
- **Holdout:** parametreleri bir kayıtla ayarla, **başka** bir kayıtla sına.

### Adım 11: Canlı ikiz (isteğe bağlı)
Gerçek sensör verisini ikizin durumuna çevir ve görselleştir (`canli/ikiz_rviz.py`: kamera → küp konumları →
RViz). Önce kayıtlı veriyle (`canli/kayittan_dene.py`), sonra canlı akışla çalıştır. Canlı ikizin işe yarar
çıktısı, gerçek ile ikizin **tahmini arasındaki farktır**. Fark büyüyorsa ya model ya kalibrasyon eskimiştir.

---

## 7. Örnek: sabit kanatlı İHA ikizi iskeleti

Bu iskeleti öğrencinin verileriyle doldur. Burada yazılan sayılar **yer tutucudur**, kullanılmadan önce ölçülmeli
ya da kaynaklandırılmalı.

```python
# params.py  (birimler: SI, açılar radyan)
@dataclass
class AirframeParams:
    mass: float = 2.0                  # MEASURE: tartı [kg]
    inertia: tuple = (0.10, 0.12, 0.20)  # MEASURE: Ixx, Iyy, Izz [kg m^2] (bifilar sarkaç ile ölçülür)
    cg_x: float = 0.0                  # MEASURE: referans noktasına göre [m]  <- deney parametresi
    wing_area: float = 0.40            # S [m^2]
    span: float = 1.6                  # b [m]
    chord: float = 0.25                # c [m]

@dataclass
class AeroParams:                      # küçük açı türevleri; kaynak: XFLR5 / AVL / rüzgâr tüneli / uçuş kaydı
    CL0: float = 0.3;  CL_alpha: float = 5.0;  CD0: float = 0.03;  k: float = 0.05     # CD = CD0 + k CL^2
    Cm0: float = 0.0;  Cm_alpha: float = -0.8; Cm_q: float = -10.0; Cm_de: float = -1.0
    alpha_stall: float = 0.26          # [rad] üstünde kaldırma çöker -> 'stall' olayı

@dataclass
class ActuatorParams:
    servo_rate: float = 6.0            # [rad/s] hız sınırı
    servo_latency: float = 0.02        # [s]
    deadband: float = 0.005            # [rad]

@dataclass
class SensorParams:
    imu_hz: float = 200;  gyro_noise: float = 0.003;  gyro_bias_walk: float = 1e-4
    gnss_hz: float = 5;   gnss_latency: float = 0.15; gnss_sigma: float = 1.5           # [m]
    pitot_sigma: float = 0.5                                                             # [m/s]

@dataclass
class EnvParams:
    wind: tuple = (0.0, 0.0, 0.0);  gust_sigma: float = 0.0;  rho: float = 1.225
```

- **Fizik:** 6-SD katı cisim + aerodinamik kuvvet ve momentler, RK4 ile `dt = 0.002-0.005 s`, ya da aynı
  parametrelerle bir JSBSim XML üret (`scene.py`'nin karşılığı).
- **Aktüatör:** komut → gecikme hattı → hız sınırı → ölü bölge → yüzey açısı.
- **Sensörler:** gerçek değere gürültü + yavaş kayan sapma + gecikme. GNSS düşük hızda ve gecikmeli.
- **Olaylar:** `stall` (α > α_stall), `overspeed`, `ground_strike`, `geofence_exit`, `load_factor_exceeded`.
  Metrikler: irtifa ve hız tutma hatasının RMS'i, yakıt/enerji.
- **Ortak arayüz:** otopilot (ArduPilot/PX4 SITL ya da kendi PID'in) sensör mesajı alır, servo komutu verir.
  Gerçek uçakta aynı mesajlar.
- **Deneyler:** `airframe.cg_x`, `actuators.servo_latency`, `env.gust_sigma`, `sensors.gyro_bias_walk`,
  `aero.Cm_alpha` taraması → hangisinde uçurum var?
- **Doğrulama:** trim (düz uçuş) noktasında gaz ve yükseliş dümeni değerleri gerçek uçuş kaydıyla tutuyor mu?
  Kısa periyot ve fugoid salınım periyotları kayıttakiyle aynı mı?

Aynı iskelet drone, araç veya başka bir robot için de geçerli: alt sistemleri ve olay adlarını değiştir, katman
yapısını koru.

---

## 8. Asistan için kontrol listesi

Öğrenciye "ikiz hazır" demeden önce:

- [ ] `SORU.md` var. Soru, başarı ölçütü ve modelin dışında kalanlar yazılı.
- [ ] Bütün sayılar tek bir parametre dosyasında. Birim ve kaynak yazılı, tahminler işaretli. Tahminlerin listesi
      öğrenciye verildi.
- [ ] Model dosyası parametreden üretiliyor.
- [ ] Aktüatör ve sensörlerin gecikme, sınır ve gürültüsü var.
- [ ] Olaylar adlı ve nedenli kaydediliyor. Denetleyici yer gerçeğini görmüyor.
- [ ] Aynı tohum aynı sonucu veriyor (test var).
- [ ] Zaman adımı yarıya inince sonuç değişmiyor (test veya deney var).
- [ ] Deney ortamı çalışıyor, en az bir hassasiyet taraması yapıldı ve yorumlandı.
- [ ] Gerçek sistemle karşılaştırma planı yazılı. Kayıt varsa fark sayıyla raporlandı.
- [ ] README'de tek komutla çalıştırma var.

---

## 9. Öğrenci için hazır istem

> Bu depodaki `IKIZ_REHBERI.md` ve `FIZIK_UYARLAMA.md` dosyalarını baştan sona oku. Kendi simülasyonumu nasıl
> yapacağımı öğrenmek istiyorum. Sistemim: **[ör. 4 rotorlu drone / sabit kanatlı model uçak / tekerlekli robot]**.
> Simülasyonda görmek istediklerim: **[ör. motor KV'sini değiştirince uçuş süresi ve akım nasıl değişir · kanat
> açıklığını değiştirince ne kadar havada kalır · Pixhawk PID ayarlarını simülasyonda nasıl yaparım]**.
> Elimdeki veriler: **[ör. STL dosyaları, tartılmış ağırlık, motor/pervane/batarya bilgisi, uçuş kaydı]**.
> Bilgisayarım: **[Windows / Ubuntu / macOS]**. Önce bana eksik bilgiler için sorular sor, sonra bir plan yaz,
> sonra çalışan en basit simülasyonu kur ve istediğim parametreyi tarayıp sonucu tabloyla göster.

Öğrenci bu istemle geldiğinde: önce `FIZIK_UYARLAMA.md` bölüm 9'daki ilgili tarifi (KV, kanat açıklığı,
Pixhawk PID, kara aracı) bul, eksik verileri sor, sonra tarifi bu deponun katman yapısıyla uygula.
