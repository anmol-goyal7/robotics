#include "so3.hpp"
#include "skew.hpp"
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
  return ((R.transpose() * R - Eigen::Matrix3d::Identity()).norm() < tol &&
          (std::abs(R.determinant() - 1)) < tol);
}

Eigen::Matrix3d MatrixExp3(const Eigen::Matrix3d &so3mat) {
  Eigen::Vector3d omgtheta = unskew(so3mat);
  double theta = omgtheta.norm();
  double eps = 1e-9;
  if (theta > -eps && theta < eps) {
    return Eigen::Matrix3d::Identity();
  }
  Eigen::Matrix3d omgmat = so3mat / theta;

  return Eigen::Matrix3d::Identity() + std::sin(theta) * omgmat +
         (1 - std::cos(theta)) * omgmat * omgmat;
}
} // namespace rigid
