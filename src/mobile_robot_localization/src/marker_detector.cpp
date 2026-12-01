// Yalçın OLGAÇ

#include "mobile_robot_localization/marker_detector.hpp"

#include <opencv2/core/version.hpp>

#if CV_VERSION_MAJOR > 4 || (CV_VERSION_MAJOR == 4 && CV_VERSION_MINOR >= 7)
#include <opencv2/objdetect/aruco_detector.hpp>
#define MRL_NEW_ARUCO_API 1
#else
#include <opencv2/aruco.hpp>
#define MRL_NEW_ARUCO_API 0
#endif

namespace mobile_robot_localization
{

namespace
{

// Fabrika ortamı için ayarlar. Köşe hassasiyeti poz doğruluğunu doğrudan
// belirlediği için sub-pixel iyileştirme açık; yanlış ID okumasın diye hata
// düzeltme oranını düşük tuttum.
template<typename Params>
void tune(Params & p)
{
  p.cornerRefinementMethod = cv::aruco::CORNER_REFINE_SUBPIX;
  p.cornerRefinementWinSize = 5;
  p.cornerRefinementMaxIterations = 50;
  p.cornerRefinementMinAccuracy = 0.01;
  p.adaptiveThreshWinSizeMin = 3;
  p.adaptiveThreshWinSizeMax = 53;
  p.adaptiveThreshWinSizeStep = 10;
  p.minMarkerPerimeterRate = 0.02;
  p.polygonalApproxAccuracyRate = 0.03;
  p.errorCorrectionRate = 0.5;
}

}  // namespace

#if MRL_NEW_ARUCO_API

struct MarkerDetector::Impl
{
  cv::aruco::ArucoDetector detector;
};

MarkerDetector::MarkerDetector(int dictionary_id)
{
  cv::aruco::DetectorParameters params;
  tune(params);
  impl_ = std::make_unique<Impl>(Impl{cv::aruco::ArucoDetector(
        cv::aruco::getPredefinedDictionary(dictionary_id), params)});
}

std::vector<Detection> MarkerDetector::detect(const cv::Mat & gray) const
{
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  impl_->detector.detectMarkers(gray, corners, ids);
  std::vector<Detection> out;
  for (size_t i = 0; i < ids.size(); ++i) {
    out.push_back({ids[i], corners[i]});
  }
  return out;
}

#else

struct MarkerDetector::Impl
{
  cv::Ptr<cv::aruco::Dictionary> dictionary;
  cv::Ptr<cv::aruco::DetectorParameters> params;
};

MarkerDetector::MarkerDetector(int dictionary_id)
: impl_(std::make_unique<Impl>())
{
  impl_->dictionary = cv::aruco::getPredefinedDictionary(dictionary_id);
  impl_->params = cv::aruco::DetectorParameters::create();
  tune(*impl_->params);
}

std::vector<Detection> MarkerDetector::detect(const cv::Mat & gray) const
{
  std::vector<int> ids;
  std::vector<std::vector<cv::Point2f>> corners;
  cv::aruco::detectMarkers(gray, impl_->dictionary, corners, ids, impl_->params);
  std::vector<Detection> out;
  for (size_t i = 0; i < ids.size(); ++i) {
    out.push_back({ids[i], corners[i]});
  }
  return out;
}

#endif

MarkerDetector::~MarkerDetector() = default;

}  // namespace mobile_robot_localization
