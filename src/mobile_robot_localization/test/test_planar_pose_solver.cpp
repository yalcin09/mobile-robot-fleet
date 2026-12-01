// Düzlemsel poz çözücü testleri. Bilinen bir robot pozundan marker köşelerini
// görüntüye izdüşürüp çözücünün aynı pozu geri bulup bulmadığına bakıyorum.
//
// Yalçın OLGAÇ

#include "mobile_robot_localization/planar_pose_solver.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <random>

using namespace mobile_robot_localization;

namespace
{

// URDF'deki kamera: base_footprint'e göre (0.725, 0, 0.338), optik frame
CameraModel urdfCamera()
{
  CameraModel c;
  c.fx = c.fy = 554.254691191187;
  c.cx = 320.5;
  c.cy = 240.5;
  c.R_base_cam << 0, 0, 1,
    -1, 0, 0,
    0, -1, 0;
  c.t_base_cam = Eigen::Vector3d(0.725, 0.0, 0.338);
  return c;
}

// Duvardaki, verilen yöne bakan marker
MarkerInfo wallMarker(int id, double x, double y, double z, double facing_yaw, double size)
{
  return makeMarker(id, Eigen::Vector3d(x, y, z),
           Eigen::Quaterniond(Eigen::AngleAxisd(facing_yaw, Eigen::Vector3d::UnitZ())), size);
}

std::array<Eigen::Vector2d, 4> projectCorners(const PlanarPoseSolver & s, const Pose2D & p,
                                              const MarkerInfo & m, double noise_px,
                                              std::mt19937 & rng)
{
  std::normal_distribution<double> n(0.0, noise_px);
  std::array<Eigen::Vector2d, 4> out;
  for (size_t k = 0; k < 4; ++k) {
    auto px = s.project(p, m.corners_map[k]);
    EXPECT_TRUE(px.has_value());
    out[k] = *px + Eigen::Vector2d(n(rng), n(rng));
  }
  return out;
}

}  // namespace

// Gürültüsüz veride poz birebir geri bulunmalı
TEST(PlanarPoseSolver, RecoversExactPose)
{
  PlanarPoseSolver solver(urdfCamera(), SolverConfig{});
  const MarkerInfo m = wallMarker(0, 6.0, 1.0, 0.6, -M_PI / 2, 0.3);
  const Pose2D truth{5.5, -1.5, 80.0 * M_PI / 180.0};
  std::mt19937 rng(1);

  const auto sol = solver.solve({{&m, projectCorners(solver, truth, m, 0.0, rng)}});
  ASSERT_TRUE(sol.has_value());
  EXPECT_FALSE(sol->ambiguous);
  EXPECT_NEAR(sol->pose.x, truth.x, 1e-6);
  EXPECT_NEAR(sol->pose.y, truth.y, 1e-6);
  EXPECT_NEAR(wrapAngle(sol->pose.yaw - truth.yaw), 0.0, 1e-7);
  EXPECT_LT(sol->rms_px, 1e-6);
}

// Uzak tek marker + piksel gürültüsü: belirsiz denmeyen her çözüm doğru olmalı
// ve hatası kovaryansın söylediği seviyede kalmalı (yanlış kola düşüp kendinden
// emin bir sonuç vermesi en kötü durum, EKF'yi zehirler).
TEST(PlanarPoseSolver, NoisyFarMarkerIsCorrectOrFlagged)
{
  PlanarPoseSolver solver(urdfCamera(), SolverConfig{});
  const MarkerInfo m = wallMarker(3, 12.0, 0.0, 0.55, M_PI, 0.3);
  std::mt19937 rng(42);
  int accepted = 0, consistent = 0;
  const int trials = 200;
  for (int i = 0; i < trials; ++i) {
    const Pose2D truth{7.0 + 0.5 * (i % 5), -0.8 + 0.4 * (i % 4), 0.1 * ((i % 7) - 3)};
    const auto sol = solver.solve({{&m, projectCorners(solver, truth, m, 0.5, rng)}});
    ASSERT_TRUE(sol.has_value());
    if (sol->ambiguous) {
      continue;
    }
    ++accepted;
    // Node'daki covariance_inflation=4 ile aynı. Ham (1.0) kovaryans bu mesafede
    // ~%87 tutarlı çıkıyor; doğrusallaştırma 5-7 m'de biraz iyimser kalıyor.
    const Eigen::Matrix3d cov = poseCovariance(*sol, 0.5, 4.0);
    const Eigen::Vector3d e(sol->pose.x - truth.x, sol->pose.y - truth.y,
      wrapAngle(sol->pose.yaw - truth.yaw));
    if (e.transpose() * cov.inverse() * e < 14.16) {  // chi2(3), %99.7
      ++consistent;
    }
  }
  std::printf("tek uzak marker: %d/%d kabul, %d tutarlı\n", accepted, trials, consistent);
  EXPECT_GT(accepted, 0);
  EXPECT_GE(consistent, accepted * 0.95);
}

// Yakın marker belirsiz sayılmamalı
TEST(PlanarPoseSolver, NearMarkerIsNotAmbiguous)
{
  PlanarPoseSolver solver(urdfCamera(), SolverConfig{});
  const MarkerInfo m = wallMarker(3, 4.0, 0.0, 0.55, M_PI, 0.3);
  std::mt19937 rng(5);
  int ambiguous = 0;
  for (int i = 0; i < 50; ++i) {
    const Pose2D truth{1.5 + 0.02 * i, 0.3, 0.2};
    const auto sol = solver.solve({{&m, projectCorners(solver, truth, m, 0.3, rng)}});
    ASSERT_TRUE(sol.has_value());
    ambiguous += sol->ambiguous ? 1 : 0;
  }
  EXPECT_LT(ambiguous, 5);
}

// İki marker birlikte görülünce belirsizlik kalkmalı ve kovaryans küçülmeli
TEST(PlanarPoseSolver, TwoMarkersBeatOne)
{
  PlanarPoseSolver solver(urdfCamera(), SolverConfig{});
  const MarkerInfo a = wallMarker(0, 8.0, -1.0, 0.55, M_PI, 0.3);
  const MarkerInfo b = wallMarker(1, 8.0, 1.0, 0.55, M_PI, 0.3);
  const Pose2D truth{3.0, 0.0, 0.0};
  std::mt19937 rng(3);
  const auto pa = projectCorners(solver, truth, a, 0.3, rng);
  const auto pb = projectCorners(solver, truth, b, 0.3, rng);

  const auto s1 = solver.solve({{&a, pa}});
  const auto s2 = solver.solve({{&a, pa}, {&b, pb}});
  ASSERT_TRUE(s1 && s2);
  EXPECT_FALSE(s2->ambiguous);
  EXPECT_LT(poseCovariance(*s2, 0.7, 1.0).trace(), poseCovariance(*s1, 0.7, 1.0).trace());
  EXPECT_NEAR(s2->pose.x, truth.x, 0.05);
  EXPECT_NEAR(s2->pose.y, truth.y, 0.05);
}

// Marker kameranın arkasındaysa izdüşüm olmamalı
TEST(PlanarPoseSolver, BehindCameraIsRejected)
{
  PlanarPoseSolver solver(urdfCamera(), SolverConfig{});
  const MarkerInfo m = wallMarker(0, -5.0, 0.0, 0.55, 0.0, 0.3);
  EXPECT_FALSE(solver.project(Pose2D{0, 0, 0}, m.corners_map[0]).has_value());
}
