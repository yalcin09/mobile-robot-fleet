# Mobil Yük Taşıyıcı Robot

Fabrika/depo ortamında tepsisiyle yük alıp hedefe götüren diferansiyel sürüşlü robot.
ROS 2 Jazzy + Gazebo Harmonic (gz-sim 8), Ubuntu 24.04.

İki parça var:

- **Robot**: tekerlek, IMU, LiDAR (ICP + sabit haritaya eşleştirme) ve marker
  verisi çift EKF ile birleştiriliyor; tekerlek kayması, gyro bias'ı ve lidarın
  kendi gövdesini görmesi EKF'den önce ele alınıyor. Sehpaya yanaşma sehpanın
  ayaklarına (lidar) ve istasyon marker'ına göre.
- **Filo**: büyük fabrika simülasyonunda çok robotlu görev ve trafik yönetimi,
  sahada yürüyen işçiler, şeride düşen engeller, yol planı editörlü operatör arayüzü.

## Workspace yapısı

```
mobile_robot/                      colcon workspace
├── src/
│   ├── mobile_robot_description   URDF/xacro, mesh'ler, RViz ayarı
│   ├── mobile_robot_gazebo        dünyalar, modeller, dokular, sim launch'ları
│   ├── mobile_robot_localization  odometri + lokalizasyon (EKF, marker, VIO, SLAM)
│   ├── mobile_robot_interfaces    filo mesaj ve servisleri
│   ├── mobile_robot_fleet         filo yöneticisi, robot ajanı, operatör arayüzü
│   ├── mobile_robot_navigation    Nav2 parametreleri (tek robot)
│   ├── mobile_robot_bringup       üst seviye launch'lar
│   └── external/open_vins         OpenVINS (sabit commit + Jazzy yaması)
└── docs/                          mimari notları
```

## Kurulum

```bash
sudo apt install ros-jazzy-robot-localization ros-jazzy-slam-toolbox ros-jazzy-rtabmap-odom \
  ros-jazzy-nav2-bringup ros-jazzy-ros-gz ros-jazzy-depth-image-proc ros-jazzy-xacro \
  libopencv-contrib-dev libyaml-cpp-dev libceres-dev libboost-all-dev python3-pyqt5

cd ~/Belgeler/robotic_ws/mobile_robot
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

OpenVINS (isteğe bağlı, sadece `vio:=openvins` için) depoda yok, ayrıca indiriliyor.
Jazzy'de header uzantıları değiştiği için küçük bir yama gerekiyor:

```bash
git clone https://github.com/rpng/open_vins.git src/external/open_vins
git -C src/external/open_vins checkout 6948812
git -C src/external/open_vins apply ../patches/open_vins_jazzy.patch
```

## Çalıştırma

```bash
# Fabrika filosu: Gazebo + filo yöneticisi + operatör arayüzü + yük üretici + işçiler
ros2 launch mobile_robot_bringup fleet_sim.launch.py robots:=3
ros2 launch mobile_robot_bringup fleet_sim.launch.py robots:=5 auto_loads:=false people:=false
#   rtf: sim hızı (varsayılan 2.4/robot sayısı; bu makinede sürdürülebilir hız)

# Tek robot (odometri geliştirme/test)
ros2 launch mobile_robot_bringup sim.launch.py
ros2 launch mobile_robot_bringup sim.launch.py vio:=openvins

# Odometri testi: robot sabit rotayı sürer, sonuçlar ground truth ile kıyaslanır
ros2 launch mobile_robot_bringup sim.launch.py evaluate:=true headless:=true rviz:=false \
  laps:=2 eval_summary:=/tmp/sonuc.json [lidar_odom:=false] [vio:=openvins]

# Gerçek robot (sürücüler eklendikten sonra)
ros2 launch mobile_robot_bringup robot.launch.py slam:=localization map:=/yol/harita
```

Tek robotta kamera görüntüsü FastDDS'in varsayılan UDP yolunda tıkandığı için
launch `FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA` ayarlıyor. Filoda robotlarda sadece
marker için gri IR kamera var, varsayılan taşıma yetiyor. Her robotun C++ düğümleri
tek bir bileşen konteynerinde (robot başına 7 süreç): 10 robotta 120 DDS katılımcısı
sınırına takılıyordu. Açılışta yarım kalan robotu filo yöneticisinin bekçisi
yeniden başlatıyor.

Filo `~/.mobile_robot_fleet/` altına yazıyor: robot logları, `status.json` (anlık
durum, hata ayıklama için), `plans/` (yol planı), `maps/` (kayıtlı haritalar).

## Operatör arayüzü

- Ortada fabrika planı, yol ağı, bölgeler, üstünde SLAM haritası (saydamlık ayarlı) ve robotlar.
  Robot ikonu CAD mesh'lerinden render edildi; renk durumu gösteriyor
  (duruyor / boş hareket / yüklü hareket / bekliyor / yük al-bırak / şarj /
  haritalama / manuel / hata), yük taşırken ortasında palet görünüyor.
- Robota tıkla: ayrıntılar (konum, hız, yük, görev, rota, lokalizasyon σ, kayma, VIO)
- **İstasyona git**, **Haritada noktaya git** (tıkla ya da sağ tık), **Manuel kontrol**
  (joystick ya da ok tuşları/WASD; emniyet alanı açık, 0.5 s komut gelmezse durur)
- Robot paneli → **Görev**: duraklat, devam et, görevi iptal et, seçili sehpadan
  yük al / sehpaya yük bırak, bu robota doğrudan görev ver (yüke gidiyorsa eski
  görevi kuyruğa geri koyar)
- Görevler: alma/bırakma istasyonu seç, sıraya ekle, iptal et
- Filo: robot ekle (boş park yerine), robot çıkar
- Haritalama: robot seç, tur başlat (şeritler, koridor, oda), kaydet. Harita
  `~/.mobile_robot_fleet/maps/` altına fabrika koordinatlarına hizalı kaydediliyor
  ve plana oturuyor.
- **Yol planı** sekmesi (editör): düğüm ekle/taşı, tek/çift yönlü yol, dar koridor
  (aynı anda tek robot), bekleme noktası, hız bölgesi / yasak alan / yaya geçidi,
  park/şarj/aktarma istasyonu ekle, sil, geri al, dosyaya kaydet/aç. "Uygula" ile
  filoya gider, etkilenen robotlar yeniden rota alır. **Yolu kapat/aç** anında uygulanır.
- **Algı**: haritadaki insan ve engeller robotların lidarından (bacak çifti = insan),
  görülmeyen nesne solup kaybolur. "Lidar" düğmesi seçili robotun ya da tüm filonun
  tarama noktalarını gösterir; **Ham lidar** geçici olarak planı gizleyip işlenmemiş
  taramayı gösterir; **Sim gerçeği** simülasyonun bildiği konumları (hata ayıklama).

## Odometri mimarisi (kısaca)

```
joint_states ─> wheel_odometry ──┐
imu ─────────────────────────────┼─> odom_preprocessor ─┬─> ekf_local   odom -> base_footprint
scan ─> [gövde ışınları temizlenir] ─> scan_clean ─┬─> icp_odometry ──^ │
                                                   └─> harita eşleştirme ─> map_pose ─┐
camera ─> marker_localizer ─> marker_pose ──────────────────────┴─> ekf_global  map -> odom
```

- **ekf_local**: sadece hız kaynakları, sürekli ve zıplamasız. Nav2 kontrolcüsü bunu kullanıyor.
- **ekf_global**: aynı hızlar + marker ve SLAM pozları. map -> odom'u sadece bu basıyor.
- **odom_preprocessor**: robot dururken gyro bias'ını kalibre ediyor, tekerlek ile
  gyro/lidar uyuşmazsa kayma deyip tekerlek kovaryansını büyütüyor.
- **marker_localizer**: marker köşelerinden (x, y, yaw) çözüyor, kovaryansı
  Jacobian'dan hesaplıyor, belirsiz (iki çözümlü), eğik bakılan ya da yönü
  tutarsız tek marker çözümlerini yayınlamıyor.
- **Harita eşleştirme** (filoda): temiz tarama fabrikanın sabit yapı ızgarasına
  (dünyadan üretilen `*_static.npz`) oturtuluyor; marker olmayan yerlerde de mutlak
  konum. Simde ortanca hata 4 cm.
- **Lidar gövde temizliği**: lidar kabuğun içinde olduğundan taramanın yarısı
  robotun kendi gövdesiydi; ICP'yi "hareket yok"a çekiyor, emniyet alanını
  tetikliyordu. Gövde kutusundaki ışınlar atılıyor (`scan_clean`).

Simde 97 m'lik test (yağlı zemin dahil): global konum tur sonunda < 1 cm, yerel
odometri 0.31 m. Ayrıntılar ve diğer konfigürasyonlar: [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)

## Marker eklemek

Marker'lar `DICT_6X6_250`, siyah kare kenarı 30 cm, etrafında bir hücre beyaz kenar.
Fabrika dünyasındaki marker'lar ve `marker_map_factory.yaml` aynı scriptten üretiliyor:

```bash
cd src/mobile_robot_gazebo/scripts
python3 generate_models.py                            # marker modelleri (0-59)
python3 build_factory_large.py                        # büyük fabrika: dünya, marker haritası,
                                                      # yol ağı, yerleşim, sabit yapı ızgarası
python3 build_factory_small.py                        # küçük fabrika (tek robot testleri)
```

Gerçek ortamda marker konumunu ölçüp `marker_map_*.yaml`'a yazmak gerekiyor
(orientation'da x ekseni marker'ın baktığı yön).

## Testler

```bash
colcon test --packages-select mobile_robot_localization mobile_robot_fleet
colcon test-result --verbose
```

Bir `.msg`/`.srv` değiştirince `mobile_robot_interfaces` paketini temiz derle
(`rm -rf build/mobile_robot_interfaces install/mobile_robot_interfaces`): eski
tip desteği kalınca yeni alan sessizce düşüyordu.

## Lisans

Tüm hakları saklıdır. Ayrıntılar: [LICENSE](LICENSE).
