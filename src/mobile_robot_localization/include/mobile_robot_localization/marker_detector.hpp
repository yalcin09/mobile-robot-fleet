// OpenCV ArUco tespitini saran küçük sınıf.
//
// OpenCV 4.7'de ArUco API'si değişti (cv::aruco::ArucoDetector). ROS Jazzy apt ile
// 4.6 geliyor, ileride sürüm değişirse sadece bu dosyaya dokunmak yetsin diye ayırdım.
//
// Yalçın OLGAÇ

#pragma once

#include <opencv2/core.hpp>

#include <memory>
#include <vector>

namespace mobile_robot_localization
{

// Tek bir tespit: marker ID'si ve görüntüdeki dört köşesi (sol üst'ten saat yönünde).
struct Detection
{
  int id;
  std::vector<cv::Point2f> corners;
};

class MarkerDetector
{
public:
  // dictionary_id: cv::aruco::PREDEFINED_DICTIONARY_NAME değeri (10 = DICT_6X6_250)
  explicit MarkerDetector(int dictionary_id);
  ~MarkerDetector();

  // Gri tonlu görüntüde marker'ları bulur. Köşeler sub-pixel iyileştirilmiş döner.
  std::vector<Detection> detect(const cv::Mat & gray) const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace mobile_robot_localization
