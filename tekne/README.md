# Tekne dijital ikizi (WAM-V)

Bu klasör, iki azimut motorlu WAM-V'nin saf Python ile yazılmış basit bir
dijital ikizidir. İkiz; 3 serbestlik dereceli yatay düzlem fiziği, sabit akıntı,
GPS/IMU, waypoint yörüngesi, PID + ileri besleme ve itki dağıtımı içerir.
Denetleyici yer gerçeğine erişmez; yalnız `SimTekne` sensör/komut arayüzünü
kullanır.

Bu model yaklaşıktır. Kavramları ve parametre duyarlılığını incelemek içindir;
gerçek WAM-V başarısını kanıtlamaz. Daha yüksek doğruluk için aynı katman yapısı
Gazebo/VRX gibi ayrıntılı bir fizik ortamına taşınabilir.

## Çalıştırma

Yeni bağımlılık gerekmez; depo ortamındaki Python 3.10+, NumPy, Matplotlib ve
pytest kullanılır. Depo kökünden (aşağıdaki `env -u PYTHONPATH` öneki yalnız ROS kurulu terminallerde gerekir;
diğerlerinde komutu doğrudan `python -m tekne.deney --gorev` biçiminde yazabilirsiniz):

```bash
# Tek nominal görev ve nedenli olaylar
env -u PYTHONPATH python3 -m tekne.deney --gorev

# Tek parametre taraması (her değer için varsayılan 5 tohum)
env -u PYTHONPATH python3 -m tekne.deney \
  --ayar env.current_speed --degerler 0 0.05 0.1 0.25 0.5

# VRX kayıtlarıyla sayısal karşılaştırma
env -u PYTHONPATH python3 -m tekne.dogrulama

# Tekne testleri
env -u PYTHONPATH python3 -m pytest -q tekne/tests
```

Tarama komutu tabloyu terminale ve `cikti/tekne/<ayar>.md` dosyasına, grafiği
`cikti/tekne/<ayar>.png` dosyasına yazar. Aynı tohum ve parametreler aynı sonucu
verir.

## VRX ile doğrulama

Aşağıdaki tablo `python3 -m tekne.dogrulama` komutunun gerçek çıktısıdır.
6 saniyelik basamaklar akıntısızdır. Fark, `(ikiz - VRX) / VRX` olarak
hesaplanmıştır.

| Deney | VRX | İkiz | Fark [%] |
|---|---:|---:|---:|
| iki motor: ileri konum | 13.350 m | 12.933 m | -3.1 |
| X kuvveti: ileri konum | 8.040 m | 8.502 m | +5.7 |
| N momenti: yön | 2.472 rad | 2.840 rad | +14.9 |
| görev: gerçek RMS konum hatası | 0.322 m | 0.034 m | -89.5 |
| görev: ölçülen RMS konum hatası | 0.322 m | 0.144 m | -55.1 |
| görev: gerçek en büyük konum hatası | 0.731 m | 0.058 m | -92.1 |
| görev: ölçülen en büyük konum hatası | 0.731 m | 0.440 m | -39.9 |
| görev süresi (planlayıcı kontrolü) | 61.140 s | 61.170 s | +0.0 |

Parametreler bu tabloya uysun diye değiştirilmedi. Basamak farkları sade motor açı
hızı ve 3-SD hidrodinamik modelden kaynaklanabilir; bu bir hipotezdir.

Görev süresi satırı bir **planlayıcı kontrolüdür**, fizik doğrulaması değildir:
iki tarafta da aynı yörünge ve tolerans mantığı taşındığı için yörünge
başlangıcından tamamlanmaya geçen 61,14/61,17 s süreleri yapım gereği eşleşir.
RMS ve en büyük hata satırları da birebir karşılaştırma değildir. VRX ölçüm
penceresi varıştan sonra 106,8 s'ye kadar sürerken ikiz metriği varışta biter.
Ayrıca ikizin ölçülen 0,144/0,440 m değerleri, gerçek 0,034/0,058 m değerlerinden
çok daha büyüktür ve varsayılan `# MEASURE` GPS gürültüsü tarafından baskılanır.
Dolayısıyla bu dört hata satırı performans üstünlüğü kanıtlamaz; aynı komutlar,
aynı sensör modeli ve aynı zaman penceresi olmadan VRX ile ikiz benzer koşullarda
karşılaştırılmış sayılmaz.

**VRX de simülatördür; gerçek tekne değildir. Bu model dalga ve rüzgâr içermez.**

## Parametre taramaları

Aşağıdaki dört tablo her değer için 5 tohumla yeniden üretildi. `Denetleyici
tamam`, değiştirilmeden taşınan görev yöneticisinin gürültülü ölçümle verdiği
karardır. `Gerçek tamam`, aynı anda gerçek konum ve yön toleranslarının da
sağlanmasını ister. RMS ve en büyük hata hem yer gerçeği hem ölçüm için ayrı
verilmiştir; süre simülasyon zamanıdır. Tepe istenen itki beş koşudaki en büyük
motor komutudur.

### Kütle

| Değer [kg] | Denetleyici tamam [%] | Gerçek tamam [%] | Gerçek RMS [m] | Gerçek en büyük [m] | Ölçülen RMS [m] | Ölçülen en büyük [m] | Tepe istenen itki [N] | İtki doyumu [%] | Süre [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 180 | 100 | 100 | 0.049 | 0.119 | 0.153 | 0.425 | 196.5 | 0 | 62.09 |
| 250 | 100 | 100 | 0.128 | 0.209 | 0.201 | 0.508 | 203.3 | 0 | 62.09 |
| 350 | 100 | 100 | 0.280 | 0.434 | 0.327 | 0.711 | 214.2 | 0 | 62.09 |
| 500 | 100 | 20 | 0.513 | 0.766 | 0.547 | 1.034 | 230.1 | 0 | 62.19 |

Denetleyici nominal 180 kg modelini kullanmaya devam eder. Kütle 180'den 500
kg'a çıktığında gerçek RMS 0,049'dan 0,513 m'ye yükselir. Denetleyici her koşuyu
tamam saysa da 500 kg'da gerçek tolerans yalnız 1/5 koşuda sağlanır; bu ayrım
gürültülü son ölçümle karar vermenin etkisidir.

### GPS konum gürültüsü

| Değer [m] | Denetleyici tamam [%] | Gerçek tamam [%] | Gerçek RMS [m] | Gerçek en büyük [m] | Ölçülen RMS [m] | Ölçülen en büyük [m] | Tepe istenen itki [N] | İtki doyumu [%] | Süre [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0.1 | 100 | 100 | 0.049 | 0.119 | 0.153 | 0.425 | 196.5 | 0 | 62.09 |
| 0.5 | 100 | 100 | 0.205 | 0.557 | 0.753 | 2.068 | 203.9 | 0 | 61.88 |
| 1 | 100 | 80 | 0.392 | 1.092 | 1.501 | 4.108 | 238.8 | 0 | 62.12 |
| 2 | 100 | 80 | 0.781 | 2.179 | 3.005 | 8.198 | 293.2 | 0 | 63.19 |

Konum gürültüsü ölçülen RMS'i 0,153'ten 3,005 m'ye çıkarırken gerçek RMS
0,049'dan 0,781 m'ye çıkar; denetleyici tamam oranı %100 kalsa da gerçek oran
1 ve 2 m gürültüde %80'dir. Bu deneyde GPS hatası her örnekte bağımsız çekilen
beyaz gürültüdür. Gerçek GPS hatası zaman içinde ilişkilidir; sapma ve yavaş
değişen bileşenler taşır. Dolayısıyla bu dayanıklılık sonucu bağımsız beyaz
gürültü varsayımına bağlıdır ve gerçek GPS için doğrudan genellenemez.

### Akıntı hızı

| Değer [m/s] | Denetleyici tamam [%] | Gerçek tamam [%] | Gerçek RMS [m] | Gerçek en büyük [m] | Ölçülen RMS [m] | Ölçülen en büyük [m] | Tepe istenen itki [N] | İtki doyumu [%] | Süre [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 0 | 100 | 100 | 0.049 | 0.119 | 0.153 | 0.425 | 196.5 | 0 | 62.09 |
| 0.05 | 100 | 0 | 0.382 | 0.653 | 0.399 | 0.904 | 192.8 | 0 | 62.29 |
| 0.1 | 100 | 0 | 0.777 | 1.281 | 0.781 | 1.517 | 196.7 | 0 | 69.45 |
| 0.25 | 80 | 0 | 1.795 | 3.105 | 1.793 | 3.335 | 209.7 | 0 | 87.68 |
| 0.5 | 0 | 0 | 3.770 | 6.087 | 3.766 | 6.304 | 233.4 | 0 | 92.09 |

Nominal denetleyicide akıntı ileri beslemesi yoktur. Varsayılan 30 s ek süre,
`integral_time = 30 s` olan yavaş integral etkinin kalıcı akıntı hatasını
kapatmasına yetmez: 0,5 m/s'de beş koşu da 92,09 s'de zaman aşımına uğrar.
Bu, teknenin hedefe ulaşamayacağı anlamına gelmez. `timeout_margin = 600 s`
ile ayrı doğrulamada denetleyici 5/5 koşuda 103,41–109,28 s arasında
`gorev_tamam` üretmiştir. Bununla birlikte olay anındaki gerçek hata 0,502–0,573
m ve gerçek yön hatası 5,22–5,93° olduğundan katı `gerçek tamam` sonucu yine
0/5'tir. Örneğin 0,1 m/s, tohum 0 koşusunda denetleyici tamam derken gerçek
bitiş hatası 0,666 m'dir; bu yüzden `tamam=False` olur.

### Azami motor itkisi

| Değer [N] | Denetleyici tamam [%] | Gerçek tamam [%] | Gerçek RMS [m] | Gerçek en büyük [m] | Ölçülen RMS [m] | Ölçülen en büyük [m] | Tepe istenen itki [N] | İtki doyumu [%] | Süre [s] |
|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| 2353 | 100 | 100 | 0.049 | 0.119 | 0.153 | 0.425 | 196.5 | 0 | 62.09 |
| 500 | 100 | 100 | 0.049 | 0.119 | 0.153 | 0.425 | 196.5 | 0 | 62.09 |
| 200 | 100 | 100 | 0.049 | 0.119 | 0.153 | 0.425 | 196.5 | 0 | 62.09 |
| 150 | 100 | 100 | 0.050 | 0.119 | 0.154 | 0.424 | 200.8 | 100 | 62.09 |
| 100 | 80 | 0 | 1.922 | 4.074 | 1.935 | 4.287 | 378.1 | 100 | 77.11 |

2353, 500 ve 200 N sınırlarında ölçülen tepe istek 196,5 N'dir ve
`itki_doyumu` oluşmaz. 150 N sınırında denetleyici doyuma karşı daha fazla
ister; beş koşudaki tepe 200,8 N'dir ve olay 5/5 koşuda oluşmasına rağmen hem
denetleyici hem gerçek başarı %100 kalır. 100 N'da tepe istek 378,1 N'ye,
`itki_doyumu` 5/5'e çıkar; denetleyici 4/5 koşuyu tamam saysa da gerçek
tolerans hiçbirinde sağlanmaz.

## Ölçülmesi gereken değerler (`# MEASURE`)

- `thrusters.angle_rate`: azimut motoru açı hızı, 2,0 rad/s tahmini.
- `sensors.gps_pos_sigma`: GPS konum standart sapması, 0,1 m tahmini.
- `sensors.gps_vel_sigma`: GPS hız standart sapması, 0,05 m/s tahmini.
- `sensors.heading_sigma`: yön standart sapması, 0,01 rad tahmini.
- `sensors.gyro_sigma`: dönüş hızı standart sapması, 0,005 rad/s tahmini.
- `mission.off_course_m`: rotadan çıkma olay eşiği, 2,0 m tahmini.

Bu değerler gerçek veya VRX zaman serilerinden ölçülmeli; bir kayıtla
uydurulursa başka bir kayıtla (holdout) doğrulanmalıdır.

## Sınırlar

Model NED (kuzey, doğu, yön) ve gövde FRD (ileri, sancak, saat yönünde
dönüş hızı) çerçevelerini kullanır. Yalpa, yunuslama, düşey hareket, dalga,
rüzgâr, sensör gecikmesi/biası ve motor elektrik modeli kapsam dışıdır.
