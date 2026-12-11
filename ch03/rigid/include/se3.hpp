#pragma once

#include <Eigen/Dense>

namespace rigid {
using Vec6 = Eigen::Matrix<double, 6, 1>;

Eigen::Matrix4d VecTose3(const Vec6 &se3);
Vec6 se3ToVec(const Eigen::Matrix4d &se3mat);

Eigen::Matrix4d RpToTrans(const Eigen::Matrix3d &R, const Eigen::Vector3d &p);
} // namespace rigid
