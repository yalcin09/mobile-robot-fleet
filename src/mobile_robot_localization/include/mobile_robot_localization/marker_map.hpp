// Haritadaki marker'ların konum bilgisini tutan yapı ve YAML okuyucu.
//
// marker_map.yaml formatı:
//   markers:
//     - id: 0
//       position: [x, y, z]          marker merkezi, map frame
//       orientation: [qx, qy, qz, qw] marker gövde frame'i; x ekseni yüzey normali
//                                      (marker'ın baktığı yön), z yukarı
//       size: 0.30                    siyah karenin kenarı (opsiyonel)
//
// Yalçın OLGAÇ

#pragma once

#include <Eigen/Dense>

#include <array>
#include <map>
#include <string>

namespace mobile_robot_localization
{

// Tek bir marker'ın haritadaki yeri ve köşelerinin map koordinatları.
struct MarkerInfo
{
  int id{0};
  double size{0.0};
  Eigen::Vector3d center_map{Eigen::Vector3d::Zero()};
  // ArUco frame'inden (x sağ, y yukarı, z normal) map'e dönüşüm
  Eigen::Matrix3d R_map_aruco{Eigen::Matrix3d::Identity()};
  // Köşeler OpenCV'nin döndürdüğü sırada: sol üst, sağ üst, sağ alt, sol alt
  std::array<Eigen::Vector3d, 4> corners_map;
};

using MarkerMap = std::map<int, MarkerInfo>;

// YAML dosyasını okuyup MarkerMap döndürür. Dosyada size yoksa default_size kullanılır.
// Hatalı dosyada std::runtime_error fırlatır.
MarkerMap loadMarkerMap(const std::string & file, double default_size);

// Gövde pozundan (merkez + quaternion) MarkerInfo kurar. YAML okuyucu ve testler kullanıyor.
MarkerInfo makeMarker(int id, const Eigen::Vector3d & center,
                      const Eigen::Quaterniond & q_map_body, double size);

}  // namespace mobile_robot_localization
