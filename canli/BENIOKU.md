# Canlı ikiz

Simülasyon "ne olurdu?" sorusunu yanıtlar. Canlı ikiz ise "şu an ne oluyor?" sorusunu yanıtlar: gerçek
kameradan bandın üstündeki küpleri bulur, kolun gerçek konumunu sürücüden okur ve ikisini RViz'de aynı 3B sahnede
gösterir. Kola komut göndermez, yalnız dinler.

![canlı algı](../belgeler/canli_algi.png)

## Donanımsız deneme

```bash
python3 canli/kayittan_dene.py        # gerçek hücreden alınmış bir kare -> cikti/canli_algi.png
```

`ornek_kare_gercek.npz` dosyasında gerçek D435'ten alınmış renk görüntüsü (640×480), hizalı derinlik (mm) ve
kameranın iç parametreleri (`K`) var. Kendi karelerinizi aynı biçimde (`rgb`, `depth_mm`, `K`) kaydedip
deneyebilirsiniz.

Algılama karedeki küplerin hepsini bulamıyor ve işlenen bant bölgesi görüntüde biraz kayık. Kalibrasyon 06.11'de
yapıldı, kare 21.11'de alındı. Aradaki sürede kamera ve bant oynamış. Gerçek dünyada kalibrasyon eskir. Bu kusur
bir alıştırma olarak bırakıldı.

## Gerçek hücrede

Gerekenler: ROS 2 Humble, `realsense2_camera` (D435, hizalı derinlik açık),
[magician_ros2](https://github.com/jkaniuka/magician_ros2) sürücüsü (`dobot_pose_raw` topic'i, `dobot_description`).

```bash
python3 canli/ikiz_rviz.py            # /canli_ikiz/isaretler (visualization_msgs/MarkerArray), 2 Hz
rviz2 -d canli/hucre.rviz
```

`ikiz_baslat.sh` bizim kurulumumuza özgüdür. Bir NVIDIA Jetson Xavier üzerinde `hucre` adlı bir Docker
konteynerinde bu klasörü `/canli` olarak bağlar, robot_state_publisher'ı (vantuzlu kol modeli), algılamayı ve
RViz'i başlatır. Kendi kurulumunuza uyarlarken örnek olarak kullanın.

## Hücreye özgü sayılar

`ikiz_rviz.py` dosyasının başındaki sabitler **bizim hücremizde ölçüldü**. Başka bir kurulumda yeniden ölçülmeli:

| Sabit | Anlamı | Nasıl ölçüldü |
|---|---|---|
| `T_0611_temas2.json` → `T_base_cam` | kamera optik çerçevesi → kol tabanı (4×4) | vantuz bant üstündeki 8 küpe dokunduruldu; her temas noktasının kol koordinatı, kameradaki pikseli ve derinliği ile eşleştirildi (Huber kayıplı en küçük kareler) |
| `BANT_Z`, `UST` | bant yüzeyi ve küp üst yüzü düzlemi (mm, kol çerçevesi) | vantuz 8 noktada küplere dokundu, düzlem uyduruldu (artık 0,7 mm) |
| `P0`, `EKSEN`, `GENISLIK` | bant merkez çizgisi, yönü, genişliği | kamera görüntüsünden bant kenarları |
| `renk_maskeleri` eşikleri | HSV renk aralıkları | gerçek karelerde küplerin ölçülen ton ve doygunluğu (sarı soluk, ray mavimsi) |

Kalibrasyon dosyasının `kaynak` ve `temas` alanları ölçümün nasıl yapıldığını kaydeder. Bir ölçümün ne zaman ve
nasıl yapıldığını her zaman dosyanın kendisine yazın.
