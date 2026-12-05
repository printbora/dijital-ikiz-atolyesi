# Deney sonuçları: neyi değiştirirsen ne olur?

`python3 ornekler/deney.py --hazir` ile üretildi. Her değer 5 tohum (farklı rastgele senaryo) × 6 küp × 80 s simülasyon zamanı = 30 küp; 1-2 küplük fark gürültüdür.
Denetleyici her yerde aynı: `cell/controller_baseline.py` (dur-kalk, kameradan algılama).
"vakum tutmadı" sayısı **deneme** sayısıdır: vantuz küpe değip tutamadığında saniyede bir kaydedilir.
"sim hızı" paralel koşuda ölçüldü, yalnız değerler arasında karşılaştırma içindir.

## `kalibrasyon.kamera_x_mm`

**Gerçek kamera, denetleyicinin kalibrasyonda bildiği yerden x yönünde kayık (el-göz kalibrasyon hatası).**

`kalibrasyon.kamera_x_mm` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 2 | 97 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.7 | 0.7 |
| 4 | 93 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 10.7 | 0.8 |
| 6 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.7 | 0.9 |
| 8 | 13 | 0 | 44 | 0 | 0 | 0 | 1 | 0 | 30.2 | 3.1 |
| 12 | 0 | 0 | 50 | 0 | 0 | 0 | 0 | 0 | — | 4.5 |

![kalibrasyon.kamera_x_mm](kalibrasyon_kamera_x_mm.png)

**Yorum:** 6 mm'ye kadar teslim %93-100, 8 mm'de %13, 12 mm'de 0. Kayma, vantuzun küp yüzündeki sızdırmazlık penceresini (~5,5 mm) aşınca vantuz küpe değiyor ama tutamıyor ("vakum tutmadı"). Eşiğin altında hiçbir belirti yok.

## `kalibrasyon.kamera_z_mm`

**Kamera yükseklik hatası: algılanan küp tepesi yanlış yükseklikte -> vantuz ya havada kalır ya ezer.**

`kalibrasyon.kamera_z_mm` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 3 | 97 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.7 | 0.6 |
| 6 | 0 | 0 | 0 | 18 | 0 | 0 | 0 | 0 | — | 0.3 |
| 10 | 0 | 0 | 0 | 18 | 0 | 0 | 0 | 0 | — | 0.3 |
| 15 | 0 | 0 | 0 | 18 | 0 | 0 | 0 | 0 | — | 0.4 |

![kalibrasyon.kamera_z_mm](kalibrasyon_kamera_z_mm.png)

**Yorum:** 3 mm'de sorun yok, 6 mm'de teslim 0 ve bütün küpler banttan düşüyor. Kol hiç denemiyor bile: algılama, bant üstünde 21-33 mm yükseklikteki pikselleri küp sayıyor; kamera 6 mm kayınca küp tepeleri bu pencerenin dışına düşüyor ve kamera küpleri göremiyor.

## `kalibrasyon.kamera_yaw_deg`

**Kameranın kendi ekseni etrafında küçük dönme hatası (açı hatası uzaklıkla büyür).**

`kalibrasyon.kamera_yaw_deg` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 0.5 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 0.7 |
| 1 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 0.9 |
| 2 | 83 | 0 | 7 | 2 | 1 | 0 | 0 | 0 | 15.6 | 1.1 |
| 3 | 0 | 0 | 50 | 0 | 0 | 0 | 0 | 0 | — | 4.0 |

![kalibrasyon.kamera_yaw_deg](kalibrasyon_kamera_yaw_deg.png)

**Yorum:** 1°'ye kadar sorun yok, 2°'de %83, 3°'de 0. Açı hatası uzaklıkla büyür: 0,5 m'de 3° yaklaşık 26 mm kayma demektir.

## `camera.depth_noise_at_1m`

**Derinlik sensörü gürültüsü (1 m'de RMS, z^2 ile büyür).**

`camera.depth_noise_at_1m` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.002 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 0.01 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 0.8 |
| 0.03 | 33 | 0 | 2 | 8 | 0 | 2 | 0 | 0 | 33.5 | 2.2 |
| 0.06 | 0 | 0 | 0 | 18 | 0 | 0 | 0 | 0 | — | 0.7 |

![camera.depth_noise_at_1m](camera_depth_noise_at_1m.png)

**Yorum:** Gerçek D435 düzeyi (0,002) ve 5 katı sorunsuz; 15 katında %33, 30 katında 0. Kayıplar çoğunlukla "banttan düşen": gürültü küp tepesini yükseklik penceresinden çıkarınca küp görülmüyor.

## `denetleyici.BELT_SPEED`

**Bant hızı (denetleyici kararı): hız arttıkça küp daha çabuk gelir ama durma/kalkma kayması artar.**

`denetleyici.BELT_SPEED` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.03 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 14.0 | 0.7 |
| 0.06 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 0.09 | 97 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 9.7 | 0.9 |
| 0.12 | 93 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 9.2 | 1.0 |

![denetleyici.BELT_SPEED](denetleyici_BELT_SPEED.png)

**Yorum:** Hızlı bant ilk teslimi 14,0 s'den 9,2 s'ye indiriyor, başarı %93-100 arasında kalıyor (1-2 küplük fark gürültü düzeyinde). Dur-kalk denetleyici bant hızına dayanıklı.

## `arm.cmd_latency`

**Komut gecikmesi (USB komutu -> hareketin başlaması).**

`arm.cmd_latency` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.03 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.8 |
| 0.1 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 11.1 | 0.7 |
| 0.3 | 93 | 1 | 0 | 0 | 1 | 0 | 0 | 0 | 12.1 | 1.1 |
| 0.6 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 13.6 | 1.9 |

![arm.cmd_latency](arm_cmd_latency.png)

**Yorum:** 0,6 s gecikme bile başarıyı düşürmüyor, yalnız ilk teslimi 10,8 s'den 13,6 s'ye geciktiriyor. Sebep denetleyicinin tasarımı: bant durunca hareket ediyor. Hareketli banttan alan bir denetleyicide bu deney çok farklı sonuç verirdi.

## `arm.joint_vel_dps`

**Kol eklem hızı tavanı (derece/s).**

`arm.joint_vel_dps` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 50 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 13.8 | 1.3 |
| 100 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 11.2 | 0.9 |
| 200 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.9 |
| 320 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 1.2 |

![arm.joint_vel_dps](arm_joint_vel_dps.png)

**Yorum:** Eklem hızı yalnız süreyi etkiliyor (50 °/s'de ilk teslim 13,8 s, 200 °/s'de 10,8 s). 200 üstü kazanç getirmiyor: hareketler kısa, ivme sınırı baskın.

## `sahne.kup_surtunme`

**Küp ve bant yüzeyinin sürtünme katsayısı (ikisi birlikte). Kaygan küp, bant hızlanıp yavaşlarken kayar.**

`sahne.kup_surtunme` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.02 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.9 | 0.8 |
| 0.05 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 0.1 | 97 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.8 |
| 0.3 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.8 |
| 1.0 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 1.0 |

![sahne.kup_surtunme](sahne_kup_surtunme.png)

**Yorum:** Sürtünme 0,02'ye inince küp bant durduktan sonra 9 mm kayıyor, ama teslim düşmüyor: denetleyici bandı durdurup 0,4 s bekliyor ve küpün yerini YENİDEN ölçüyor. İlk koşuda yalnız küpün sürtünmesi değiştirilmişti ve hiçbir etki görülmedi, çünkü MuJoCo temas eden iki yüzeyin sürtünmesinden büyüğünü kullanır (bant 0,9 kalmıştı).

## `conveyor.tilt_deg`

**Bantın kendi ekseni etrafında yana eğikliği.**

`conveyor.tilt_deg` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 3 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 0.8 |
| 6 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.9 |
| 10 | 93 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 10.8 | 1.1 |

![conveyor.tilt_deg](conveyor_tilt_deg.png)

**Yorum:** 10°'ye kadar başarı %93-100. tan(10°) = 0,18, küp-bant sürtünmesinden (0,9) çok küçük: küp yana kaymaz. Kayma ancak sürtünme bu değerin altına inince başlar.

## `arm.suction_radius`

**Vantuz yarıçapı: büyük vantuz küp yüzünde daha az hata payı bırakır (sızdırmazlık penceresi).**

`arm.suction_radius` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.006 | 97 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 0.008 | 93 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 0.6 |
| 0.01 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.8 |
| 0.012 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 1.0 |

![arm.suction_radius](arm_suction_radius.png)

**Yorum:** Vantuz yarıçapı 6-12 mm arasında fark yok. Sızdırmazlık payı 9,5 mm'den 3,5 mm'ye daralıyor ama kalibrasyon doğruyken vantuz küpün ortasına bu payın içinde iniyor. Pay, ancak başka bir hatayla (ör. kalibrasyon) birleşince önem kazanır.

## `parts.mass`

**Küp kütlesi. Bu ikizde vakum ideal bir kaynak (weld) olduğu için kütle tutuşu ETKİLEMEZ: modelin modellemediği şey sonucu değiştirmez.**

`parts.mass` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.005 | 97 | 0 | 0 | 0 | 0 | 1 | 0 | 0 | 10.8 | 0.7 |
| 0.01 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 0.05 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 0.8 |
| 0.2 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 1.0 |

![parts.mass](parts_mass.png)

**Yorum:** Kütleyi 40 kat değiştirmek hiçbir şeyi değiştirmiyor (farklar gürültü düzeyinde). Vakum ideal kaynak (weld) olarak modellendi, kuvvet sınırı yok. Bu ikiz "vakum ağır küpü tutar mı?" sorusuna CEVAP VEREMEZ.

## `timestep`

**Fizik motorunun zaman adımı [s]: küçük adım = doğru ama yavaş; büyük adım = hızlı ama temaslar bozulur.**

`timestep` — her değer 5 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0.001 | 93 | 0 | 0 | 0 | 2 | 0 | 0 | 0 | 10.8 | 0.6 |
| 0.002 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.7 |
| 0.004 | 97 | 0 | 0 | 0 | 1 | 0 | 0 | 0 | 10.8 | 0.9 |
| 0.008 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.9 | 1.0 |

![timestep](timestep.png)

**Yorum:** 1-8 ms arasında sonuç değişmiyor. Bu model için 2 ms güvenli; 8 ms'de de bozulma yok. Her yeni ikizde bu deneyi yap: sonuç zaman adımına bağlıysa adım çok büyüktür.

