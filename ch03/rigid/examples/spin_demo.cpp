#include "skew.hpp"
#include "so3.hpp"

#include <cstdio>

#include <Eigen/Dense>

int main() {
  const Eigen::Vector3d w = Eigen::Vector3d::Random();
  const Eigen::Vector3d p = Eigen::Vector3d::Random();
  const Eigen::Matrix3d S = rigid::skew(w);

  std::printf("[w]p - w x p      : %g\n", (S * p - w.cross(p)).norm());
  std::printf("[w] + [w]^T       : %g\n", (S + S.transpose()).norm());
  std::printf("unskew(skew(w))-w : %g\n", (rigid::unskew(S) - w).norm());

  // TODO: Euler integration of R_dot = [w]R
  return 0;
}
