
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

Eigen::Matrix3d RotInv(const Eigen::Matrix3d &S) { return S.transpose(); }

std::pair<double, Eigen::Vector3d> AxisAng3(const Eigen::Vector3d &expc3) {

  double theta = std::sqrt(expc3(0) * expc3(0) + expc3(1) * expc3(1) +
                           expc3(2) * expc3(2));
  if (theta < 1e-9) {
    return {theta, Eigen::Vector3d::Zero()};
  }
  Eigen::Vector3d axis;
  axis << expc3(0) / theta, expc3(1) / theta, expc3(2) / theta;

  return {theta, axis};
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

Eigen::Matrix3d MatrixLog3(const Eigen::Matrix3d &R) {
  const double eps = 1e-9;
  if (std::abs(R.trace() - 3) < eps) {
    return Eigen::Matrix3d::Zero();
  }
  if (std::abs(R.trace() + 1) < eps) {
    Eigen::Vector3d w2;
    if (std::abs(1 + R(2, 2)) > eps) {
      double scalefactor = 1 / std::sqrt(2 * (1 + R(2, 2)));
      w2 << scalefactor * R(0, 2), scalefactor * R(1, 2),
          scalefactor * (1 + R(2, 2));
    } else if (std::abs(1 + R(1, 1)) > eps) {
      double scalefactor = 1 / std::sqrt(2 * (1 + R(1, 1)));
      w2 << scalefactor * R(0, 1), scalefactor * (1 + R(1, 1)),
          scalefactor * R(2, 1);
    } else {
      double scalefactor = 1 / std::sqrt(2 * (1 + R(0, 0)));
      w2 << scalefactor * (1 + R(0, 0)), scalefactor * R(1, 0),
          scalefactor * R(2, 0);
    }
    return skew(w2 * M_PI);
  }

  double theta = std::acos((R.trace() - 1) / 2);
  Eigen::Matrix3d omgtheta = (R - R.transpose()) / (2 * std::sin(theta));
  return omgtheta * theta;
}
} // namespace rigid
