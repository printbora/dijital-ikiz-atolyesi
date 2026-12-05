# Deney sonuçları: neyi değiştirirsen ne olur?

`python3 ornekler/deney.py --hazir` ile üretildi. Her değer 3 tohum × 6 küp × 80 s simülasyon zamanı.
Denetleyici her yerde aynı: `cell/controller_baseline.py` (dur-kalk, kameradan algılama).
"vakum tutmadı" sayısı **deneme** sayısıdır: vantuz küpe değip tutamadığında saniyede bir kaydedilir.
"sim hızı" paralel koşuda ölçüldü, yalnız değerler arasında karşılaştırma içindir.

## `kalibrasyon.kamera_x_mm`

**Gerçek kamera, denetleyicinin kalibrasyonda bildiği yerden x yönünde kayık (el-göz kalibrasyon hatası).**

`kalibrasyon.kamera_x_mm` — her değer 3 tohum × 6 küp

| değer | teslim % | ezilen | vakum tutmadı (deneme) | banttan düşen | düşürülen | yanlış kutu | çarpılan | kol alarmı | ilk teslim [s] | sim hızı (×gerçek) |
|---|---|---|---|---|---|---|---|---|---|---|
| 0 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.8 | 0.8 |
| 2 | 94 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.7 | 0.8 |
| 4 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.7 | 0.9 |
| 6 | 100 | 0 | 0 | 0 | 0 | 0 | 0 | 0 | 10.7 | 0.8 |
| 8 | 11 | 0 | 28 | 0 | 0 | 0 | 0 | 0 | 10.4 | 5.0 |
| 12 | 0 | 0 | 30 | 0 | 0 | 0 | 0 | 0 | — | 5.6 |

![kalibrasyon.kamera_x_mm](kalibrasyon_kamera_x_mm.png)

**Yorum:** 6 mm'ye kadar teslim %94-100, 8 mm'de %11, 12 mm'de 0. Kayma vantuzun küp yüzündeki sızdırmazlık penceresini (~5,5 mm) aşınca vantuz küpe değiyor ama tutamıyor (vakum tutmadı). Hata eşiğin altındayken hiçbir belirti yok: tek noktada denemek sağlamlığı göstermez.

