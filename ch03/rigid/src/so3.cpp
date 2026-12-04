#include "so3.hpp"

#include <cmath>

namespace rigid {

Eigen::Matrix3d RotX(double theta) {
  Eigen::Matrix3d R;
  // clang-format off
  R << 1.0, 0.0,              0.0,
       0.0, std::cos(theta), -std::sin(theta),
       0.0, std::sin(theta),  std::cos(theta);
  // clang-format on
  return R;
}

Eigen::Matrix3d RotY(double theta) {
  Eigen::Matrix3d R;
  // clang-format off
  R <<  std::cos(theta), 0.0, std::sin(theta),
        0.0,             1.0, 0.0,
       -std::sin(theta), 0.0, std::cos(theta);
  // clang-format on
  return R;
}

Eigen::Matrix3d RotZ(double theta) {
  Eigen::Matrix3d R;
  // clang-format off
  R << std::cos(theta), -std::sin(theta), 0.0,
       std::sin(theta),  std::cos(theta), 0.0,
       0.0,              0.0,             1.0;
  // clang-format on
  return R;
}

bool isSO3(const Eigen::Matrix3d &R, double tol) {
  if ((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() < tol &&
      (std::abs(R.determinant() - 1)) < tol)
    return true;
  else
    return false;
}
} // namespace rigid
