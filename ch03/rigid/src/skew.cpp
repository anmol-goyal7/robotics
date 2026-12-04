#include "skew.hpp"

namespace rigid {

Eigen::Matrix3d skew(const Eigen::Vector3d &w) {
  Eigen::Matrix3d S;
  // clang-format off
  S <<  0.0,  -w(2),  w(1),
        w(2),  0.0,  -w(0),
       -w(1),  w(0),  0.0;
  // clang-format on
  return S;
}

Eigen::Vector3d unskew(const Eigen::Matrix3d &S) {
  return Eigen::Vector3d(S(2, 1), S(0, 2), S(1, 0));
}
} // namespace rigid
