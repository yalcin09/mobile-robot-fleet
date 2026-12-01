# Odometri ve Lokalizasyon Mimarisi

Yalçın OLGAÇ

## Amaç

Robot fabrikada palet/koli arasında dolaşıp istasyonlardan yük alıyor. İki ayrı
ihtiyaç var:

1. **Yerel odometri** (`odom -> base_footprint`): kısa vadede pürüzsüz, zıplamayan
   hız ve poz. Nav2 kontrolcüsü bununla sürüyor.
2. **Global konum** (`map -> odom`): haritada drift'siz mutlak konum. Rota
   planlama ve istasyona yaklaşma bununla yapılıyor.

Bunları tek EKF'de karıştırınca ya odom frame zıplıyor (marker düzeltmesi gelince)
ya da mutlak bilgi kullanılamıyordu. O yüzden REP-105'teki gibi iki EKF var.

## Veri akışı

```
                 ┌──────────────────┐
joint_states ───>│ wheel_odometry   │── /encoder_odometry ──┐
                 └──────────────────┘                       │
imu ────────────────────────────────────────────────────────┤
                 ┌──────────────────┐                       v
scan ───────────>│ icp_odometry     │── /odom_lidar ──> odom_preprocessor
                 └──────────────────┘        │          │ /wheel/odometry
                                             │          │ /imu/corrected
                                             v          v
                                       ┌─────────────────────┐
                                       │ ekf_local  (odom)   │── odom -> base_footprint
                                       └─────────────────────┘
                                       ┌─────────────────────┐
camera ─> marker_localizer ─ /marker_pose ─>│ ekf_global (map) │── map -> odom
scan ──> slam_toolbox ────── /slam_pose ───>│                  │
                                       └─────────────────────┘
```

## Bileşenler

### wheel_odometry (C++)
`joint_states`'ten diferansiyel sürüş kinematiği. Odometri her ölçüm mesajında,
ölçümün kendi zaman damgasıyla hesaplanıyor (eskiden timer'la ve `now()` ile
hesaplanıyordu, mesaj ile timer arasındaki faz kayması hızda sıçrama yapıyordu).
Hız kovaryansı hıza bağlı. Pozisyon kovaryansı bilerek büyük: EKF tekerlekten
sadece hız alıyor.

### odom_preprocessor (Python)
robot_localization'ın yapamadığı iki iş:

- **Duruşta gyro bias kalibrasyonu**: tekerlekler 0.8 s durursa gyro_z ölçümü
  bias kabul edilip üstel ortalamayla takip ediliyor. Bias belirsizliği son
  kalibrasyondan beri geçen süreyle büyüyor ve kovaryansa ekleniyor.
- **Kayma tespiti**: tekerlek ω ↔ gyro ω ve tekerlek vx ↔ LiDAR vx karşılaştırması.
  Kayma varken tekerlek kovaryansı σ ≥ 1 m/s'ye çekiliyor, EKF IMU ve LiDAR'a yaslanıyor.

Hesaplar `mobile_robot_localization/` Python paketinde (`gyro_bias`,
`motion_state`, `slip_detector`), node sadece bağlantıyı yapıyor. Testleri
`test/test_preprocessing.py`.

### icp_odometry (rtabmap)
2D scan'den frame-to-map ICP. Tekerlek kaymasından tamamen bağımsız ikinci hız
kaynağı. EKF'de bu kaynağa Mahalanobis kapısı yok: tekerlek kaydığında EKF önce
tekerleğe kayıyor, kapı olursa doğruyu söyleyen lidarı aykırı diye atıyor.

### marker_localizer (C++)
- `marker_detector`: OpenCV ArUco sarmalayıcı (4.6 ve 4.7+ API farkı burada).
- `marker_map`: YAML'dan marker konumları ve köşelerinin map koordinatları.
- `planar_pose_solver`: robot zeminde olduğu için 6-DoF yerine (x, y, yaw) çözümü.
  Başlangıç adayları SQPNP ve marker uzaklığıyla yaw taraması; birkaç başlangıçtan
  Gauss-Newton; kovaryans Jacobian'dan. Tek ve uzak marker'da iki eşdeğer çözüm
  çıkabiliyor, bu durumda sonuç "ambiguous" işaretlenip yayınlanmıyor.
  Testleri `test/test_planar_pose_solver.cpp`.

Kamera-base dönüşümü TF'den okunuyor. Eski kodda bu elle yazılmıştı ve marker
frame'i world frame gibi kullanılıyordu; sentetik testte robot konumu
(5.5, −1.5, 80°) iken (6.47, 1.27, −91°) hesaplıyordu.

### slam_toolbox
Scan matching açık. Kendi `map -> odom` yayını kapalı (`transform_publish_period: 0`),
`map -> odom`'un tek sahibi global EKF.

- **mapping** modunda sadece harita çıkarıyor, pozu füzyona girmiyor. Harita o anda
  odometriden inşa edildiği için bağımsız bir ölçüm değil; simde marker görünmeyen
  anlarda global EKF'yi metrelerce kaydırdı.
- **localization** modunda (kayıtlı haritaya karşı) `/slam_pose` global EKF'ye giriyor.

Fabrika dünyasında haritalama zor: kolonlar 8 m'de bir, raf ayakları eşit aralıklı,
hol 30 m ve lidar menzili 20 m. slam_toolbox ilk metrelerde robotu başlangıca geri
yapıştırdı (aynı anda rtabmap ICP odometrisi cm seviyesindeydi). Haritayı
çıkarırken yavaş sür, ilk turda dönüş noktalarında dur; gerekirse
`correlation_search_space_dimension` ve `minimum_travel_distance` ile oyna.

## Marker yerleşimi

Kamera önde ve yatay FOV 80°. Pratik kurallar:

- Marker robot şeridine yanal olarak en fazla ~2 m uzakta olmalı. 4 m yandaki
  kolonlara koyduğum ilk marker'lar hiç görülmedi.
- Yüzü robotun geliş yönüne dönük olmalı (karşıdan ±45°).
- 30 cm marker için faydalı mesafe 1.5–5 m. Daha uzak için marker'ı büyütmek gerekir.
- İstasyon önlerine mutlaka marker: yanaşma hassasiyeti oradan geliyor.
- Etrafında beyaz kenar şart, kenarsız marker koyu zeminde bulunamıyor.

## Simülasyonda yakalanan sorunlar (kayıt)

| Sorun | Etki | Çözüm |
|---|---|---|
| Tekerlek mesh yarıçapı 0.135, odometri 0.125 kullanıyordu | ~%8 mesafe hatası | xacro'da tek parametre |
| `base_footprint` zeminde değildi | marker/kamera yükseklik hesabı yanlış | base_joint z ofseti |
| Marker çözümü yanlış frame zinciri | metrelerce yanlış düzeltme | planar_pose_solver + test |
| RGBD-VO hız ve yaw işareti ters | EKF'ye ters hız giriyordu | rtabmap odometrisine geçildi |
| slam_toolbox scan matching kapalı | SLAM'in odometriye katkısı yoktu | açıldı |
| Haritalama modundaki SLAM pozu füzyondaydı | global EKF 3.3 m kaydı | sadece localization modunda fuse |
| Marker dokusu aynalıydı, kolon marker'ları FOV dışındaydı | hiç tespit yoktu | doku düzeltildi, kolonlar şeride 2 m |
| Caster mesh 2 mm eşiğe takılıyordu | robot sıkıştı, tekerlek 270 m saydı | küre çarpışma |
| Kaymada LiDAR Mahalanobis kapısına takıldı | yerel EKF tekerleği izledi | kapı kaldırıldı, kovaryans tabanı |
| Nav2 `robot_radius: 0.55` | 1.5 x 0.95 m gövde için küçük | gerçek footprint poligonu |
| gz multicast Wi-Fi'de engelli | spawn servisi cevapsız | `GZ_IP=127.0.0.1` |
| Arkada kalan gz sunucusu yeni simle karıştı | iki simin topic'leri aynı yere aktı | launch başına `GZ_PARTITION` |
| robot_localization boş topic adında çöküyor | kaynak kapatılınca global EKF düştü | girişler launch'ta kuruluyor |
| Tekerlek yaw hızı EKF'deydi | yağlı zeminde yerel yaw 10° kaçtı | yaw hızı sadece gyro + lidar |

## Simülasyon sonuçları

Fabrika dünyası, 2 tur, 97 m. Rota üzerinde yağlı zemin (μ=0.05) var, her turda
iki kez geçiliyor; yük alma/bırakma noktalarında 3-4 s duruş. Referans Gazebo
ground truth. Komut:

```bash
ros2 launch mobile_robot_bringup sim.launch.py evaluate:=true laps:=2 headless:=true rviz:=false \
  eval_summary:=/tmp/sonuc.json [lidar_odom:=false] [visual_odom:=true]
```

| Konfigürasyon | Tekerlek (ham) | Yerel EKF (odom) son hata | Global EKF (map) son hata / RMSE |
|---|---|---|---|
| A: tekerlek + IMU + LiDAR ICP + marker | 7.20 m, yaw −32° | **0.31 m**, yaw 0.75° | **0.7 cm** / 12.7 cm |
| B: tekerlek + IMU + marker | 7.19 m | 1.12 m, yaw 9.9° | 0.8 cm / 13.2 cm |
| C: B + VIO (rtabmap RGB-D) | 7.19 m | 2.94 m, yaw −13.6° | 0.7 cm / 12.2 cm |

Okuması:
- Tekerlek tek başına yağlı zeminde %7.4 drift yapıyor; kayma tespiti olmasa EKF de onu izliyordu.
- LiDAR ICP yerel odometrinin bel kemiği. Tek başına 97 m'de 1.6 cm. Simde lidar
  ideal; gerçekte daha kötü olacak ama yine de en güvenilir hız kaynağı.
- Global EKF'yi marker'lar taşıyor; her üç konfigürasyonda tur sonunda < 1 cm.
  RMSE'nin ~13 cm olması marker'ların arasında (5-8 m'lik boşluklarda) yerel
  odometriye kalınmasından.
- C satırı ilk denemeydi (rtabmap RGB-D VO, düz renkli dünya, kamera ~3 Hz).

### OpenVINS (sıkı bağlı stereo VIO)

`vio:=openvins`: OpenVINS MSCKF, stereo IR (RealSense D455 geometrisi, 95 mm) + IMU.
Simde sırayla şunları düzelttim, her biri ayrı ölçümle bulundu:

| Sorun | Belirti | Çözüm |
|---|---|---|
| Dünya düz renkli | VO takibi sürekli kopuyor | prosedürel dokular (beton, panel, koli, kolon bandı) |
| Kamera ROS'a 2 Hz ulaşıyor | Gazebo 15 Hz üretiyor | FastDDS `LARGE_DATA` (paylaşımlı bellek) |
| `--headless-rendering` yazılım render'ına düşüyor | kamera 2.7 Hz | ekran varsa GLX üzerinden GPU |
| Mono VIO ölçeği göremiyor | 97 m'de 17 m kayma | stereo IR çifti |
| Kare damgası ≠ çekim anı (render gecikmesi) | VIO hızı holün ortasında 1.5x | `calib_cam_timeoffset: true` |
| VIO açısal hızı = aynı gyro | EKF gyro'yu iki kez sayıp lidarı bastırdı (yaw 9.5°) | VIO'dan sadece ileri hız |

Lidarsız konfigürasyonda (tekerlek + IMU + marker) stereo OpenVINS'in etkisi, 97 m:

| | Yerel son hata | Yerel yaw | Global RMSE |
|---|---|---|---|
| VIO yok | 1.12 m | 9.9° | 13.2 cm |
| OpenVINS | **0.74 m** | **2.6°** | **10.9 cm** |

Yani lidar arızalanırsa ya da dejenere kalırsa (uzun boş koridor) VIO yedek olarak
anlamlı katkı veriyor. Lidar varken VIO'nun ek katkısı (son düzeltmeyle, sadece ileri
hız) henüz ölçülmedi; filoda varsayılan `vio:=none`.

## Filo

```
                 /fleet/status (FleetStatus) ──────────────> operatör arayüzü (PyQt5)
fleet_manager <──── /robotN/fleet/state (RobotState) ──── robot_agent (her robotta)
     │  ───────── /robotN/fleet/route (RouteCommand) ────>      │ cmd_vel, tray_cmd
     │  servisler: add_task, cancel_task, add_robot, remove_robot,   │ perception/* (insan, engel)
     │             send_robot, set_manual, mapping, edit_plan, robot_command
load_generator ── add_task (üretim hatları, mal kabul, depo, oda)
sim_cargo / sim_people ── Gazebo (yük, sehpa, işçi, düşen palet) [sadece sim]
```

- **Yol planı** (`graph.py`): yönlü düğüm/kenar ağı + kenar özellikleri (hız, dar koridor),
  bölgeler (hız, yasak, yaya geçidi), kapalı kenar/düğüm. Fabrika üreticisi varsayılanı
  yazıyor, editörde değişen plan `~/.mobile_robot_fleet/plans/` altında kalıcı.
- **Trafik**: düğüm rezervasyonu (`allowed_index`). Kol ağızları, dar koridor uçları ve
  yaya geçitleri "beklenmez" düğüm: robot ancak öbür taraftaki ilk bekleme noktasına
  kadar alabiliyorsa giriyor (dar koridorda aynı anda tek robot, karşıdan gelen ağızda
  değil geride bekliyor).
- **Kilitlenme**: bekleme grafındaki döngü (`find_wait_cycles`); döngüdeki yüksüz robot
  diğerlerinin düğümlerinden kaçınan yeni rota alıyor, yoksa sırasını bırakıyor.
  6 s'dir engel/hata ile duran robot sadece gövdesinin olduğu yeri tutuyor; arkasındakiler
  varsa başka yoldan.
- **Görev**: en yakın, bataryası yeterli (≥ %35) robota. İş yokken < %55 olan fırsat
  şarjına gidiyor. Operatör duraklatabiliyor, iptal edebiliyor, doğrudan görev verebiliyor.
- **Bekçi**: 90 s içinde konum üretmeyen (yarım açılmış) robot yeniden başlatılıyor.

### Robot ajanı

- Yol takibi, parça başına hız sınırı (hız bölgesi, yaya geçidi 0.3 m/s).
- **Emniyet**: lidar koruma/uyarı alanı; sehpaya girerken ve çıkarken dar yan sınır.
- **Engelden dolaşma** (`bypass.py`): şeritte ilerdeki nesne insansa (bacak çifti)
  bekleniyor; sabit nesneyse 0.8 s sonra durmadan yana kayılıyor. Engel hafızası her
  taramada güncelleniyor, arka taraf geniş çıkarsa kayma artıyor; kayılacak bant hem
  lidarla hem sabit haritayla (kolon, sehpa) kontrol ediliyor. Dar koridorda, yaya
  geçidinde ve istasyon kolunda dolaşma yok.
- **Sehpaya yanaşma**: direksiyon sehpanın sol/sağ ayak sıralarının orta çizgisine göre
  (lidar), konum ve derinlik istasyon marker'ıyla düzeltilmiş pozdan. Takılırsa eksen
  üzerinde geri çekilip yeniden giriyor (en fazla 3). Çıkış geri geri.
- **Algı**: taramada sabit yapı ve robotlar dışında kalan noktalar kümelenip insan /
  olası insan / engel olarak yayınlanıyor. Tarama haritaya %45'ten az oturuyorsa (poz
  bozuk) yayınlanmıyor.
- Konum belirsizliği > 1.5 m: yerinde dönerek marker ve yapı arıyor, olmazsa operatör.

Simde 3-5 robot, 14 işçi ve şeride düşen paletle otomatik modda görevler uçtan uca
tamamlanıyor; robotların konum hatası en fazla ~10 cm.

## Gerçek robota geçerken

1. Tekerlek yarıçapı ve aks mesafesini ölç (UMBmark kare testi), `wheel_odometry.yaml`.
2. IMU'yu tekerlek ekseni üstüne, titreşim sönümleyici ile monte et. Gürültü
   değerlerini datasheet'ten `odom_preprocessor` parametrelerine yaz.
3. Kamera iç parametrelerini kalibre et (`camera_calibration`), dış parametreyi URDF'e işle.
4. Marker konumlarını ölç (total station veya lazer metre), `marker_map_*.yaml`.
5. Önce `slam:=mapping` ile harita çıkar, kaydet, sonra `slam:=localization`.
