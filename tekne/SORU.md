# Tekne dijital ikizinin sorusu

## Cevaplanacak soru

WAM-V'nin kütlesi, GPS konum gürültüsü, akıntı hızı ya da motor itki sınırı
değiştiğinde waypoint takibi ne zaman bozulur?

Bu ikiz, bu soruya yaklaşık cevap veren basit bir modeldir. Daha yüksek doğruluk
gerektiğinde aynı katmanlar Gazebo/VRX gibi daha ayrıntılı bir fizik ortamına taşınmalıdır.

## Başarı ölçütü

- Son waypoint'te konum hatası en çok 0,5 m olmalıdır.
- Son yön hatası en çok 5° olmalıdır.
- Nominal koşuda en büyük yörünge konum hatası 1,1 m'den küçük olmalıdır.
- Aynı tohum ve aynı parametreler aynı sonucu vermelidir.
- Zaman adımı 0,01 s'den 0,005 s'ye indiğinde RMS konum hatası %20'den
  fazla değişmemelidir.

Modelin en hızlı önemli olayı motor açısının değişimidir. 2 rad/s açı
hızı ve 0,01 s zaman adımı, her adımda en çok 0,02 rad değişim verir.

## Kapsam dışı

- Dalga ve rüzgâr modeli
- 6 serbestlik dereceli yalpa, yunuslama ve düşey hareket
- ROS, Gazebo/VRX, Docker ve canlı tekne bağlantısı
- MPC/NMPC ve durum kestiricisi
- 3B görselleştirme
- Motor/pervane elektrik ve akışkan dinamiği

VRX de gerçek tekne değil bir simülatördür. Bu modelin başarısı, gerçek
WAM-V'de başarı kanıtı sayılmaz.

GPS konum hatası bu basit modelde her örnekte bağımsız çekilen beyaz
gürültüdür. Gerçek GPS hatası zaman içinde ilişkilidir; bu nedenle GPS
gürültüsü taramasından çıkan sonuçlar bu varsayıma bağlıdır ve gerçek sisteme
doğrudan genellenemez.
