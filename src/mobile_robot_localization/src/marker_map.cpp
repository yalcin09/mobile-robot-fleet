// Yalçın OLGAÇ

#include "mobile_robot_localization/marker_map.hpp"

#include <yaml-cpp/yaml.h>

#include <stdexcept>

namespace mobile_robot_localization
{

MarkerInfo makeMarker(int id, const Eigen::Vector3d & center,
                      const Eigen::Quaterniond & q_map_body, double size)
{
  // ArUco frame'inin gövde frame'indeki eksenleri:
  //   ArUco x = gövde y (marker'a karşıdan bakana göre sağ)
  //   ArUco y = gövde z (yukarı)
  //   ArUco z = gövde x (yüzey normali)
  Eigen::Matrix3d R_body_aruco;
  R_body_aruco.col(0) = Eigen::Vector3d::UnitY();
  R_body_aruco.col(1) = Eigen::Vector3d::UnitZ();
  R_body_aruco.col(2) = Eigen::Vector3d::UnitX();

  MarkerInfo m;
  m.id = id;
  m.size = size;
  m.center_map = center;
  m.R_map_aruco = q_map_body.normalized().toRotationMatrix() * R_body_aruco;

  const double h = size / 2.0;
  const std::array<Eigen::Vector3d, 4> local = {
    Eigen::Vector3d(-h, h, 0), Eigen::Vector3d(h, h, 0),
    Eigen::Vector3d(h, -h, 0), Eigen::Vector3d(-h, -h, 0)};
  for (size_t k = 0; k < 4; ++k) {
    m.corners_map[k] = center + m.R_map_aruco * local[k];
  }
  return m;
}

MarkerMap loadMarkerMap(const std::string & file, double default_size)
{
  const YAML::Node root = YAML::LoadFile(file);
  if (!root["markers"]) {
    throw std::runtime_error("'markers' anahtarı yok: " + file);
  }

  MarkerMap out;
  for (const auto & node : root["markers"]) {
    if (!node["id"] || !node["position"] || node["position"].size() != 3 ||
      !node["orientation"] || node["orientation"].size() != 4)
    {
      throw std::runtime_error("eksik marker tanımı: " + file);
    }
    const int id = node["id"].as<int>();
    const Eigen::Vector3d c(node["position"][0].as<double>(),
      node["position"][1].as<double>(), node["position"][2].as<double>());
    // YAML sırası x, y, z, w; Eigen kurucusu w, x, y, z
    const Eigen::Quaterniond q(node["orientation"][3].as<double>(),
      node["orientation"][0].as<double>(), node["orientation"][1].as<double>(),
      node["orientation"][2].as<double>());
    const double size = node["size"] ? node["size"].as<double>() : default_size;
    out[id] = makeMarker(id, c, q, size);
  }
  return out;
}

}  // namespace mobile_robot_localization
